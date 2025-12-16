# Visual SLAM Phase 2: Loop Closure & Relocalization

Building on the foundation of Phase 1, this module adds three critical capabilities that transform a basic visual odometry system into a robust SLAM solution: **Keyframe Database**, **Loop Closure Detection**, and **Relocalization**.

## What This Project Does

**Input:** Same video walkthrough as Phase 1 (recorded on phone)

**Output:**
- Reusable keyframe map database
- Drift-corrected camera trajectory
- Loop closure detection and visualization
- Relocalization capability on saved maps

```
Video Walkthrough → SLAM Pipeline → Keyframe DB → Loop Closure → Corrected Map
                                         ↓
                              Relocalization on saved map
```

---

## The Problem Phase 2 Solves

### Drift Accumulation

Every pose estimate has small errors. Over hundreds of frames, these errors compound:

```
Reality (walked a square):         Phase 1 output (with drift):
┌──────────────┐                   ┌──────────────┐
│              │                   │              │
│   START      │                   │   START      │
│     │        │                   │     │        │
│     └────┐   │                   │     └────┐   │
│          │   │                   │          │   │
│   ┌──────┘   │                   │       ┌──┘   │
│   │          │                   │       │      │
│ END=START    │                   │     END      │
│ (same spot)  │                   │   (gap!)     │
└──────────────┘                   └──────────────┘
```

**Phase 2 detects the loop and corrects all poses to close the gap.**

---

## Pipeline Overview

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                         PHASE 1 (Base SLAM)                                 │
│  Video → Frames → Features → Matches → Poses → Point Cloud                  │
└─────────────────────────────────────────────────────────────────────────────┘
                                    │
                                    ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│                         PHASE 2 (This Module)                               │
│                                                                             │
│  ┌───────────────┐    ┌───────────────┐    ┌───────────────┐               │
│  │   Keyframe    │    │     Loop      │    │  Pose Graph   │               │
│  │   Database    │ → │    Closure    │ → │ Optimization  │               │
│  └───────────────┘    └───────────────┘    └───────────────┘               │
│          │                                                                  │
│          ▼                                                                  │
│  ┌───────────────┐                                                         │
│  │ Relocalization│                                                         │
│  └───────────────┘                                                         │
└─────────────────────────────────────────────────────────────────────────────┘
```

### The 4 New Components

| Component | What It Does | Key Technology |
|-----------|--------------|----------------|
| Keyframe Database | Store representative frames with poses | Global descriptors |
| Place Recognition | Find similar-looking saved locations | Cosine similarity |
| Loop Closure | Detect revisited places, measure drift | Three-condition filter |
| Pose Graph Optimization | Distribute error to close loops | Iterative refinement |

---

## Key Concepts

### Keyframe Selection

Not every frame is worth storing. Keyframes are selected when the camera has moved or rotated significantly:

```
All frames:    [0][1][2][3][4][5][6][7][8][9][10][11][12]...
                │        │           │              │
Keyframes:     [0]      [4]         [9]           [12]...
               ↑        ↑           ↑              ↑
            start    moved 5+    rotated 15°    new area
                     units
```

**Selection criteria:**
- Translation > 5 units from last keyframe, OR
- Rotation > 15 degrees from last keyframe

### Global Descriptors

Each keyframe stores a 256-dimensional "summary" of its visual content:

```
2048 local descriptors (256-dim each)
            │
            ▼  average
    1 global descriptor (256-dim)
```

This enables fast similarity search without matching thousands of individual features.

### Loop Closure Detection: Three-Condition Filter

A true loop closure requires ALL three conditions:

| Condition | Check | Purpose |
|-----------|-------|---------|
| **Visual Similarity** | Descriptor similarity > 0.85 | Frames look alike |
| **Spatial Proximity** | Position distance < 10% of trajectory | Frames are physically close |
| **Path Distance** | Path traveled > 30% of trajectory | You went away and came back |

**Why all three?**

```
Similar hallways at different locations:
  Visual: ✓ (looks similar)
  Spatial: ✗ (far apart)
  → NOT a loop closure

Consecutive frames in same spot:
  Visual: ✓ (looks similar)
  Spatial: ✓ (close together)
  Path: ✗ (didn't travel far)
  → NOT a loop closure

Actually returned to start:
  Visual: ✓ (same place)
  Spatial: ✓ (same position)
  Path: ✓ (walked the whole loop)
  → TRUE loop closure
```

### Pose Graph Optimization

When a loop closure is detected, the error is distributed across all intermediate poses:

```
Before:  START●───────────────────────●END
                                      ↑
                                 (should be at START)

After:   START●═══════════════════════●END
              ↖                      ↗
               Each pose shifts slightly
               to close the gap smoothly
```

### Relocalization

Given a single image, find your position on a saved map:

```
Step 1: Extract features from query image
Step 2: Find top 5 similar keyframes (global descriptor search)
Step 3: Full feature matching with candidates
Step 4: Estimate pose relative to best match
Step 5: Convert to absolute map coordinates
```

**Use case:** Robot picks up where it left off, or recovers from tracking loss.

---

## Results

The pipeline produces:

1. **Keyframe Database** - Persistent map for reuse
2. **Loop Closures** - Detected revisit events
3. **Corrected Trajectory** - Drift-free camera path
4. **Relocalization** - Position estimates on saved map

### Expected Behavior

| Scenario | Loop Closures | Trajectory Change |
|----------|---------------|-------------------|
| One-way path (no backtracking) | 0 detected | None (correct) |
| Walk in a circle back to start | 1+ detected | Closes the loop |
| Figure-8 pattern | Multiple detected | Multiple corrections |

---

## Technical Details

### Dependencies

- PyTorch (deep learning)
- OpenCV (computer vision)
- LightGlue (feature matching)
- NumPy, SciPy, Matplotlib

### Key Parameters

| Parameter | Value | Purpose |
|-----------|-------|---------|
| `min_distance` | 3.0 | Minimum translation between keyframes |
| `min_rotation` | 10.0 | Minimum rotation (degrees) between keyframes |
| `similarity_threshold` | 0.85 | Minimum descriptor similarity for loop closure |
| `min_inliers` | 50 | Minimum feature matches to confirm loop closure |
| `min_path_distance_ratio` | 0.3 | Path must be >30% of trajectory for loop closure |
| `max_position_distance` | 10% | Max spatial distance for loop closure candidates |

### Output Files

All outputs saved to `slam_project_output_phase2/`:

| File | Description |
|------|-------------|
| `keyframe_map.pkl` | Keyframe database (reusable) |
| `keyframes.png` | Keyframe positions visualization |
| `loop_closures.png` | Detected loop closures |
| `pose_graph_optimization.png` | Before/after comparison |
| `relocalization_test.png` | Relocalization results |
| `phase2_summary.png` | Combined visualization |

---

## Comparison: Phase 1 vs Phase 2

| Aspect | Phase 1 | Phase 2 |
|--------|---------|---------|
| Drift handling | Accumulates | Corrected via loop closure |
| Map persistence | None | Keyframe database saved |
| Tracking loss | Start over | Relocalize on saved map |
| Revisited places | Treated as new | Recognized and used |
| Output | Single-use map | Reusable map system |

---

## Limitations & Future Work

### Current Limitations

1. **Simple Place Recognition** - Uses mean descriptor; NetVLAD would be more robust
2. **Basic Optimization** - Iterative method; g2o/GTSAM would be more accurate
3. **Single Session** - No multi-session map merging yet
4. **Offline Only** - Not optimized for real-time performance

### Future Improvements

| Feature | Description |
|---------|-------------|
| **NetVLAD** | CNN-based place recognition for better accuracy |
| **g2o/GTSAM** | Proper graph optimization for loop closure |
| **Multi-session** | Merge maps from different recording sessions |
| **Real-time** | Optimize for live camera feed |
| **Semantic Loop Closure** | Use object detection to improve matching |

---

## Files

| File | Description |
|------|-------------|
| `visual_slam_phase2.ipynb` | Main Colab notebook (standalone) |
| `visual_slam_phase2_DETAILED_NOTES.md` | Cell-by-cell technical documentation |
| `visual_slam_phase2_readme.md` | This file |

**Note:** Phase 2 is completely standalone. It processes the input video from scratch and saves to a separate output directory.

---

## References

- **NetVLAD**: Arandjelovic et al., "NetVLAD: CNN architecture for weakly supervised place recognition" (2016)
- **g2o**: Kummerle et al., "g2o: A General Framework for Graph Optimization" (2011)
- **Pose Graph SLAM**: Lu & Milios, "Globally Consistent Range Scan Alignment" (1997)
- **SuperPoint**: DeTone et al., "SuperPoint: Self-Supervised Interest Point Detection" (2018)
- **LightGlue**: Lindenberger et al., "LightGlue: Local Feature Matching at Light Speed" (2023)

---

## Quick Start

1. Upload your video to Google Drive as `slam_original_video.MOV`
2. Open `visual_slam_phase2.ipynb` in Google Colab
3. Run all cells
4. Find results in `slam_project_output_phase2/`

**For best loop closure results:** Record a video where you return to the starting point!
