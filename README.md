# RealSense-Based Hand Pose Tracking System for Human-Machine Interface

> **IIT Jodhpur — Department of Computer Science and Engineering**  
> Robotics Project | Aditya Padhy (B22CS103) · Tharakdatta Hegde (B22CS102)

A real-time, vision-based hand and body pose tracking pipeline designed as a **Human-Machine Interface (HMI)** for robotic arm teleoperation. The system captures live video, extracts 23 joint angles spanning the shoulder, elbow, wrist, and all five finger joints using MediaPipe Holistic, and transmits them over serial for robot control.

---

## Table of Contents

- [Overview](#overview)
- [Features](#features)
- [System Architecture](#system-architecture)
- [Installation](#installation)
- [Usage](#usage)
- [Command-Line Arguments](#command-line-arguments)

---

## Overview

Traditional HMI approaches — data gloves, multi-camera marker systems — are accurate but expensive and lab-constrained. This project builds a cost-effective pipeline using an **OAK-D depth camera** (or any USB webcam as fallback) and **MediaPipe Holistic** to achieve calibration-free, real-time joint angle estimation suitable for robot teleoperation at the ASAR Lab, IIT Jodhpur.

All joint angles are computed using a **three-point cosine formula** on world-normalised landmarks, making the system inherently scale-invariant — no per-user calibration required.

---

## Features

- 📷 **Dual camera support** — Luxonis OAK-D (DepthAI) at up to 4K, with automatic fallback to any USB webcam
- 🦾 **23 joint angles** — right shoulder (pitch, yaw), elbow, wrist (pitch, yaw, roll), and all five finger joints (16 angles)
- 🔧 **Configurable low-pass filter** — first-order exponential moving average to suppress landmark jitter
- 📡 **Rate-limited serial output** — structured packet transmission at up to 10 Hz
- 🔍 **3-plane debug visualisation** — real-time orthogonal views (XY front, XZ top, YZ side) alongside the annotated camera feed
- ⚡ **Modular architecture** — clean camera abstraction layer, easy to extend or swap hardware backends

---

## System Architecture

```
┌─────────────────────────────────┐
│        Camera Abstraction       │
│  DepthAICam  │  OpenCVCam       │  ← depthai_cam.py / opencv_cam.py
│  (OAK-D)     │  (USB Webcam)    │
└──────────────┬──────────────────┘
               │ RGB Frame
               ▼
┌─────────────────────────────────┐
│      MediaPipe Holistic         │
│  33 body landmarks (world)      │
│  21 right-hand landmarks (3D)   │
└──────────────┬──────────────────┘
               │ Landmarks
               ▼
┌─────────────────────────────────┐
│     Angle Computation           │  ← controller.py
│  3-point cosine formula         │
│  Hand normalisation (Rodrigues) │
│  23-element θ vector            │
└──────────────┬──────────────────┘
               │
       ┌───────┴───────┐
       ▼               ▼
  Low-Pass Filter   Debug Views
  (EMA, α=0.25)    (XY / XZ / YZ)
       │
       ▼
  Serial / Console Output (≤10 Hz)
```

---

## Installation

**Python 3.8+** is required.

```bash
git clone https://github.com/aditya-padhy/Robotics-Project.git
cd Robotics-Project
pip install -r requirements.txt
```

> **OAK-D users:** Make sure the DepthAI SDK and USB rules are set up correctly. See the [Luxonis docs](https://docs.luxonis.com/en/latest/pages/tutorials/first_steps/) for platform-specific setup.

---

## Usage

**With OAK-D camera (auto-detected):**
```bash
python controller.py
```

**Force USB webcam even if OAK-D is connected:**
```bash
python controller.py --force-webcam
```

**Disable debug visualisation windows:**
```bash
python controller.py --nodebug
```

**Custom filter and resolution:**
```bash
python controller.py --lpf-value 0.15 --preview-width 1280 --preview-height 720
```

**Runtime controls:**
- Press `d` — toggle debug plane views
- Press `q` — quit

---

## Command-Line Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `--nodebug` | off | Disable the three orthogonal debug plane views |
| `--force-webcam` | off | Use webcam even if an OAK-D device is detected |
| `--oakd-capture-width` | 3840 | OAK-D capture width |
| `--oakd-capture-height` | 2160 | OAK-D capture height |
| `--webcam-capture-width` | 1920 | Webcam capture width |
| `--webcam-capture-height` | 1080 | Webcam capture height |
| `--preview-width` | 1280 | Display/preview width |
| `--preview-height` | 720 | Display/preview height |
| `--lpf-value` | 0.25 | Low-pass filter coefficient α (1.0 = no filtering) |

---

*Indian Institute of Technology Jodhpur — April 2026*
