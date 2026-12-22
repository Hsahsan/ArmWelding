# Validation Report: ASSEMBLY_URDF

## Status: PASS

## Summary

| Metric | Value |
|--------|-------|
| Links | 7 |
| Joints | 6 |
| Assemblies | 1 |
| Root | `base_link` |
| Errors | 0 |
| Warnings | 0 |

## Kinematic Tree

```
base_link [primitive]
  └─ Revolute_13 [continuous]
    link_1 [BAKE] [primitive]
      └─ Revolute_2 [revolute]
        link_2 [BAKE] [primitive]
          └─ Revolute_14 [revolute]
            link_3 [BAKE] [primitive]
              └─ Revolute_4 [continuous]
                link_4 [BAKE] [primitive]
                  └─ Revolute_5 [revolute]
                    link_5 [BAKE] [primitive]
                      └─ Revolute_6 [continuous]
                        link_6 [BAKE] [primitive]
```

## Collision Geometry

| Link | Source | Shape/File |
|------|--------|------------|
| `base_link` | primitive STL | box |
| `link_1` | primitive STL | cylinder |
| `link_2` | primitive STL | box |
| `link_3` | primitive STL | box |
| `link_4` | primitive STL | box |
| `link_5` | primitive STL | box |
| `link_6` | primitive STL | box |

## Mesh Bake Offsets

Links where joint frame ≠ component origin. Visual/inertial/collision origins shifted.

| Link | Offset (mm) |
|------|-------------|
| `link_1` | (1608.2, 1155.6, -93.4) |
| `link_2` | (-597.8, 1031.3, -1894.8) |
| `link_3` | (-425.4, 120.2, 841.8) |
| `link_4` | (356.5, -711.4, -383.2) |
| `link_5` | (-372.2, 784.0, 1169.5) |
| `link_6` | (-842.2, -1568.3, -623.5) |
