# Digital Twin of Lunar/Mars Rover

> **Version:** v1.0.0  
> Power system simulation for lunar and Mars rover operations

---

##  Getting Started

### Clone the Repository
```bash
git clone git@bitbucket.org:lunar_outpost_field_session/power_model.git
```

---

##  Docker Setup

### Build the Container

1. Start the `ros2:humble` container in Docker Desktop

2. Build the Docker image:
```bash
   docker build
```

3. Run the container with volume mount:
```bash
   docker run -v "<absolute path to your local repository>:/home/power_model/src" --rm -it ros:humble
```
   >  **Note:** Replace `<absolute path to your local repository>` with your actual local path

### Container Environment

Navigate to the working directory:
```bash
cd /home/power_model
```

Verify you're running as root:
```bash
whoami  # Should return: root
```

---

## Build & Run

### Build the Workspace
```bash
colcon build
```

### Source the Setup
```bash
source install/setup.bash
```

### Run a Node
```bash
ros2 run <package name> <node name>
```

---

##  Launch Components

### Terminal 1: All Models at 1x Real Speed
```bash
ros2 launch launch_model launch_model_1x.launch.py
```

### Alternative: Terminal 1: All models at 2000x Speed
```bash
ros2 launch launch_model launch_model_2000x.launch.py
```

---

## Testing

### Run All Unit Tests
```bash
colcon build
colcon test
```

### View Specific Test Failures
```bash
colcon test --packages-select <package name> --event-handlers console_direct+
```

---

## Code Quality

### Fix C++ Code Smells (Automated)
```bash
ament_uncrustify --reformat <dir>
```

### View Python Code Smells (Manual Resolution Required)
```bash
ament_flake8 <dir>
```

---

## Doxygen Documentation

### To Run Doxygen Commands and View Documentation
```bash
1. Run doxygen doxygen.txt in the main repository
2. Cd into doxygen_docs
3. Cd into html
4. Ls and verify that index.html exists
5. On Mac, run open index.html to view the documentation in a browser
```

---

## Additional Documentation

- **ROS2 Documentation:** [docs.ros.org](https://docs.ros.org)
- **Docker Documentation:** [docs.docker.com](https://docs.docker.com)

---
