# Robot Arm Simulation

A web-based robot arm simulation with interactive joint angle controls, dual view visualization (top and side views), and configurable limb lengths.

## Features

- **Interactive Joint Controls**: Adjust base rotation, shoulder, elbow, and wrist angles using sliders
- **Dual View Visualization**: See both top view (X-Y plane) and side view (R-Z plane) simultaneously
- **Real-time Updates**: See the arm position update in real-time as you adjust angles
- **Angle & Distance Information**: View detailed angle and distance information at the bottom of the screen
- **Settings Page**: Configure limb lengths including:
  - Base to Shoulder Offset (l_bs)
  - Upper Arm Length (l1)
  - Forearm Length (l2)
  - Wrist Length (l3)
  - Wrist Tool Offset (l_wt)
  - Tool Z Offset (offset_z)

## Project Structure

```
robot-arm-simulation/
├── app.py                 # Flask backend server
├── requirements.txt       # Python dependencies
├── inverse-kinematics.py  # Original kinematics calculations
├── static/
│   ├── css/
│   │   └── style.css      # Styling for the web interface
│   └── js/
│       └── main.js        # Frontend JavaScript for visualization
└── templates/
    ├── index.html         # Main simulation page
    └── settings.html      # Settings page for limb configuration
```

## Installation

1. Create a virtual environment (recommended):
   ```bash
   python3 -m venv venv
   source venv/bin/activate  # On Windows: venv\Scripts\activate
   ```

2. Install dependencies:
   ```bash
   pip install -r requirements.txt
   ```

## Running the Application

1. Start the Flask server:
   ```bash
   python app.py
   ```

2. Open your browser and navigate to:
   - **Main Simulation**: http://localhost:5000
   - **Settings**: http://localhost:5000/settings

## API Endpoints

- `GET /` - Main simulation page
- `GET /settings` - Settings page
- `POST /api/calculate` - Calculate arm positions from joint angles
  - Body: `{"base": 0, "shoulder": 45, "elbow": 45, "wrist": 0}`
- `GET /api/config` - Get current configuration
- `POST /api/config` - Update configuration
- `POST /api/config/reset` - Reset configuration to defaults

## Usage

### Main Page
1. Use the sliders on the left panel to adjust joint angles:
   - **Base Rotation**: -180° to 180°
   - **Shoulder**: 0° to 180°
   - **Elbow**: -180° to 180°
   - **Wrist**: -180° to 180°

2. View the robot arm in real-time on both the top view and side view canvases.

3. Check the information panel at the bottom for:
   - Current angles of all joints
   - X, Y, Z coordinates of the end effector
   - Radial distance and total distance from origin

### Settings Page
1. Modify any limb length by entering a new value in meters
2. Click "Save Settings" to apply changes
3. Click "Reset to Defaults" to restore original values

## Screenshots

The interface includes:
- A dark-themed modern UI
- Color-coded arm segments (cyan for upper arm, orange for forearm, red for wrist)
- Interactive sliders with real-time feedback
- Grid overlays for precise positioning

## License

MIT License
