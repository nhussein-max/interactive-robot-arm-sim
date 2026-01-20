from flask import Flask, render_template, jsonify, request
import math
import json
import os

app = Flask(__name__)

# Default limb lengths configuration
DEFAULT_CONFIG = {
    'l_bs': 0.1333,      # Base to shoulder offset
    'l1': 0.425,         # Shoulder to elbow (upper arm)
    'l2': 0.39225,       # Elbow to wrist (forearm)
    'l3': 0.1267,        # Wrist to tool
    'l_wt': 0.0997,      # Wrist to tool offset
    'offset_z': 0.14     # Tool Z offset
}

CONFIG_FILE = 'arm_config.json'

def load_config():
    """Load configuration from file or use defaults"""
    if os.path.exists(CONFIG_FILE):
        try:
            with open(CONFIG_FILE, 'r') as f:
                return json.load(f)
        except:
            return DEFAULT_CONFIG.copy()
    return DEFAULT_CONFIG.copy()

def save_config(config):
    """Save configuration to file"""
    with open(CONFIG_FILE, 'w') as f:
        json.dump(config, f, indent=2)

def calculate_arm_positions(base_angle, shoulder_angle, elbow_angle, wrist_angle, config):
    """
    Calculate the 3D positions of each joint given the angles.
    Returns positions for top view and side view.
    """
    l_bs = config['l_bs']
    l1 = config['l1']
    l2 = config['l2']
    l3 = config['l3']
    offset_z = config['offset_z']
    
    # Convert angles to radians
    base_rad = math.radians(base_angle)
    shoulder_rad = math.radians(shoulder_angle)
    elbow_rad = math.radians(elbow_angle)
    wrist_rad = math.radians(wrist_angle)
    
    # Calculate line angle for top view (perpendicular to base)
    line_angle = math.pi/2 + base_rad
    
    # Base tangent point
    cx = l_bs * math.cos(base_rad)
    cy = l_bs * math.sin(base_rad)
    
    # Shoulder joint position (end of upper arm)
    # Top view (x, y projection)
    x1_top = cx + l1 * math.cos(shoulder_rad) * math.cos(line_angle)
    y1_top = cy + l1 * math.cos(shoulder_rad) * math.sin(line_angle)
    z1 = l1 * math.sin(shoulder_rad)
    
    # Elbow joint position (end of forearm)
    elbow_combined = shoulder_rad - elbow_rad
    x2_top = x1_top + l2 * math.cos(elbow_combined) * math.cos(line_angle)
    y2_top = y1_top + l2 * math.cos(elbow_combined) * math.sin(line_angle)
    z2 = z1 + l2 * math.sin(elbow_combined)
    
    # Wrist/Tool position
    wrist_combined = elbow_combined - wrist_rad
    x3_top = x2_top + l3 * math.cos(wrist_combined) * math.cos(line_angle)
    y3_top = y2_top + l3 * math.cos(wrist_combined) * math.sin(line_angle)
    z3 = z2 + l3 * math.sin(wrist_combined)
    
    # Side view positions (r, z plane)
    # r is the radial distance from the rotation axis
    r0 = 0
    r1 = l1 * math.cos(shoulder_rad)
    r2 = r1 + l2 * math.cos(elbow_combined)
    r3 = r2 + l3 * math.cos(wrist_combined)
    
    # Calculate overall distance from origin
    distance_xy = math.sqrt(x3_top**2 + y3_top**2)
    distance_xyz = math.sqrt(x3_top**2 + y3_top**2 + (z3 - offset_z)**2)
    
    return {
        'top_view': {
            'base': {'x': 0, 'y': 0},
            'base_tangent': {'x': cx, 'y': cy},
            'shoulder': {'x': x1_top, 'y': y1_top},
            'elbow': {'x': x2_top, 'y': y2_top},
            'wrist': {'x': x3_top, 'y': y3_top}
        },
        'side_view': {
            'base': {'r': 0, 'z': 0},
            'shoulder': {'r': r1, 'z': z1},
            'elbow': {'r': r2, 'z': z2},
            'wrist': {'r': r3, 'z': z3},
            'tool': {'r': r3, 'z': z3 - offset_z}
        },
        'angles': {
            'base': base_angle,
            'shoulder': shoulder_angle,
            'elbow': elbow_angle,
            'wrist': wrist_angle
        },
        'distances': {
            'x': round(x3_top, 4),
            'y': round(y3_top, 4),
            'z': round(z3 - offset_z, 4),
            'r': round(distance_xy, 4),
            'total': round(distance_xyz, 4)
        },
        'joint_positions': {
            'base_tangent': {'x': round(cx, 4), 'y': round(cy, 4), 'z': 0},
            'shoulder': {'x': round(x1_top, 4), 'y': round(y1_top, 4), 'z': round(z1, 4)},
            'elbow': {'x': round(x2_top, 4), 'y': round(y2_top, 4), 'z': round(z2, 4)},
            'wrist': {'x': round(x3_top, 4), 'y': round(y3_top, 4), 'z': round(z3, 4)},
            'tool': {'x': round(x3_top, 4), 'y': round(y3_top, 4), 'z': round(z3 - offset_z, 4)}
        }
    }

@app.route('/')
def index():
    """Main page with robot arm visualization"""
    config = load_config()
    return render_template('index.html', config=config)

@app.route('/settings')
def settings():
    """Settings page for configuring limb lengths"""
    config = load_config()
    return render_template('settings.html', config=config)

@app.route('/api/calculate', methods=['POST'])
def calculate():
    """API endpoint to calculate arm positions based on joint angles"""
    data = request.get_json()
    config = load_config()
    
    base_angle = float(data.get('base', 0))
    shoulder_angle = float(data.get('shoulder', 90))
    elbow_angle = float(data.get('elbow', 0))
    wrist_angle = float(data.get('wrist', 0))
    
    result = calculate_arm_positions(base_angle, shoulder_angle, elbow_angle, wrist_angle, config)
    return jsonify(result)

@app.route('/api/config', methods=['GET'])
def get_config():
    """Get current configuration"""
    return jsonify(load_config())

@app.route('/api/config', methods=['POST'])
def update_config():
    """Update configuration"""
    data = request.get_json()
    config = load_config()
    
    # Update only valid keys
    for key in DEFAULT_CONFIG.keys():
        if key in data:
            try:
                config[key] = float(data[key])
            except (ValueError, TypeError):
                pass
    
    save_config(config)
    return jsonify({'status': 'success', 'config': config})

@app.route('/api/config/reset', methods=['POST'])
def reset_config():
    """Reset configuration to defaults"""
    save_config(DEFAULT_CONFIG.copy())
    return jsonify({'status': 'success', 'config': DEFAULT_CONFIG})

if __name__ == '__main__':
    app.run(debug=True, host='0.0.0.0', port=5000)
