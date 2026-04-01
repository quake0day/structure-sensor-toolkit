# Structure Sensor Toolkit

A collection of tools for the **Structure Sensor ST01** connected via hacker cable to a Windows PC.

## Projects

### 1. Night Vision (`night-vision/`)
Real-time garden night vision system using IR + depth streams.

**Features:**
- IR night vision with green tint and CLAHE contrast enhancement
- Depth colormap visualization (multiple colormaps)
- Motion detection with auto-screenshot and red alert overlay
- Video recording (AVI)
- Multiple view modes (dual, IR only, depth only, motion detect)
- Fullscreen support

**Controls:**
| Key | Action |
|-----|--------|
| `v` | Cycle view mode |
| `d` | Toggle motion detection |
| `r` | Start/stop recording |
| `s` | Screenshot |
| `f` | Fullscreen |
| `+/-` | Adjust motion sensitivity |
| `q/ESC` | Quit |

### 2. 3D Scanner (`3d-scanner/`)
Web-based 3D scanning application with turntable workflow and AI mesh reconstruction.

**Architecture:**
```
Structure Sensor → C++ Backend (WebSocket) → Web Frontend (Three.js)
                                           → Python AI Service (Open3D)
```

**Components:**
- `backend/` — C++ WebSocket server (OpenNI2 + uWebSockets)
- `frontend/` — Three.js web UI for scanning and 3D viewing
- `ai-service/` — Python FastAPI mesh reconstruction (Open3D Poisson)
- `turntable/` — 3D-printable turntable STL files

### 3. Turntable (`3d-scanner/turntable/`)
3D-printable scanning turntable with angle markings.

**Requires:** 608 bearing (22mm OD, 8mm ID) + M8 bolt

## Prerequisites

- Windows 10/11
- Visual Studio 2022 (C++ workload)
- Structure Sensor ST01 + Hacker Cable
- OpenNI2 SDK
- Python 3.12+
- Node.js (optional, for frontend dev)
- NVIDIA GPU (for AI reconstruction)

## Quick Start

### Setup Dependencies
```bash
# Clone vcpkg and install C++ deps
git clone https://github.com/microsoft/vcpkg.git --depth 1
./vcpkg/bootstrap-vcpkg.bat
./vcpkg/vcpkg install opencv4[highgui]:x64-windows uwebsockets:x64-windows nlohmann-json:x64-windows

# Install Python deps
pip install open3d trimesh fastapi uvicorn python-multipart manifold3d

# Build OpenNI2 from source (for PS1080 driver)
git clone https://github.com/OpenNI/OpenNI2.git deps/OpenNI2_src --depth 1
# See docs for build instructions
```

### Night Vision
```bash
cd night-vision/build/Release
./depth_viewer.exe
```

### 3D Scanner
```bash
# Terminal 1: C++ backend
cd 3d-scanner/backend/build/Release
./scan_server.exe

# Terminal 2: Python AI service
cd 3d-scanner/ai-service
python app.py

# Open browser: http://localhost:8080
```

## Hardware Setup

1. Connect Structure Sensor ST01 via hacker cable to USB port
2. Install PrimeSense driver from `deps/OpenNI2/Driver/dpinst-amd64.exe`
3. Set `UsbInterface=0` in `OpenNI2/Drivers/PS1080.ini`
4. Disable USB power saving in Device Manager

## License

MIT
