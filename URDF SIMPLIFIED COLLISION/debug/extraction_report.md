# Extraction Report: ASSEMBLY URDF v1

**Exported:** 2026-10-17T22:15:33.179782
**Exporter:** v3.1.1

## Summary

| Metric | Value |
|--------|-------|
| Occurrences | 7 |
| Subassemblies | 0 |
| Leaf components | 7 |
| Joints (total) | 6 |
| As-built joints | 0 |
| Regular joints | 6 |
| Max nesting depth | 0 |

## Assembly Hierarchy

```
[ASSEMBLY_URDF]  (design root)
  ├── base_link  (116342.9g)
  ├── link_1  (16607.2g)
  ├── link_2  (68488.9g)
  ├── link_3  (53427.8g)
  ├── link_4  (13870.0g)
  ├── link_5  (6076.9g)
  ├── link_6  (362.4g)
```

## Occurrences

### Depth 0

#### 🔧 COMPONENT: `base_link`

| Property | Value |
|----------|-------|
| Full path | `base_link:1` |
| Component name | base_link |
| Depth | 0 |
| Path segments | base_link |
| **Transforms** | |
| Global position (m) | (0.000000, 0.000000, 0.000000) |
| Global position (mm) | (0.00, 0.00, 0.00) |
| Local transform (m) | (0.000000, 0.000000, 0.000000) |
| Assembly context depth | 0 |
| transform2 (m) | (0.000000, 0.000000, 0.000000) |
| **Physical** | |
| Mass | 116.342929 kg (116342.929 g) |
| Volume | 1.790121e-02 m³ |
| Density | 6499.2 kg/m³ |
| Surface area | 1.978338e+00 m² |
| Body count | 6 |
| CoM (component-local, m) | (-0.000052, -0.133468, -0.089596) |
| CoM (global, m) | (-0.000052, -0.133468, -0.089596) |
| CoM (global, mm) | (-0.05, -133.47, -89.60) |
| **Inertia at origin (kg·m²)** | |
| Ixx, Iyy, Izz | 8.604920e+00, 2.040387e+00, 7.876479e+00 |
| Ixy, Ixz, Iyz | -1.071565e-03, -3.565328e-04, -1.651178e+00 |
| **Inertia at CoM (kg·m²)** | |
| Ixx, Iyy, Izz | 5.598495e+00, 1.106453e+00, 5.803987e+00 |
| Ixy, Ixz, Iyz | -2.707596e-04, 1.810417e-04, -2.599312e-01 |
| Bounding box (m) | 0.4700 × 0.8250 × 0.2090 |
| Bounding box (mm) | 470.00 × 825.00 × 209.00 |
| **Material & Appearance** | |
| Material | Steel_AISI_5210_517_H |
| Appearance | Steel_Satin |
| Color (RGB 0-1) | (0.627, 0.627, 0.627) |
| Color (RGB 0-255) | (160, 160, 160) |
| **Per-body breakdown** | |
| Body 0: Body1 | mass=11489.278g, material=Steel_AISI_5210_517_H, inertia_src=api |
| Body 1: Body2 | mass=11530.846g, material=Aluminum_5052, inertia_src=api |
| Body 2: Body3 | mass=973.761g, material=Aluminum_5052, inertia_src=api |
| Body 3: Body4 | mass=22710.745g, material=Steel, inertia_src=api |
| Body 4: Body5 | mass=41977.931g, material=Steel, inertia_src=api |
| Body 5: Body6 | mass=27660.368g, material=Steel, inertia_src=api |

#### 🔧 COMPONENT: `link_1`

| Property | Value |
|----------|-------|
| Full path | `link_1:1` |
| Component name | link_1 |
| Depth | 0 |
| Path segments | link_1 |
| **Transforms** | |
| Global position (m) | (1.608231, 1.155643, -0.049897) |
| Global position (mm) | (1608.23, 1155.64, -49.90) |
| Local transform (m) | (1.608231, 1.155643, -0.049897) |
| Assembly context depth | 0 |
| transform2 (m) | (1.608231, 1.155643, -0.049897) |
| **Physical** | |
| Mass | 16.607189 kg (16607.189 g) |
| Volume | 6.196712e-03 m³ |
| Density | 2680.0 kg/m³ |
| Surface area | 6.799593e-01 m² |
| Body count | 2 |
| CoM (component-local, m) | (-1.608231, 0.178809, 1.069372) |
| CoM (global, m) | (-0.000001, 1.334452, 1.019475) |
| CoM (global, mm) | (-0.00, 1334.45, 1019.48) |
| **Inertia at origin (kg·m²)** | |
| Ixx, Iyy, Izz | 1.991603e+01, 6.236895e+01, 4.388955e+01 |
| Ixy, Ixz, Iyz | 4.775659e+00, 2.856101e+01, -3.074687e+00 |
| **Inertia at CoM (kg·m²)** | |
| Ixx, Iyy, Izz | 3.937927e-01, 4.247126e-01, 4.056132e-01 |
| Ixy, Ixz, Iyz | 4.334699e-07, 1.227034e-07, 1.008246e-01 |
| Bounding box (m) | 0.3700 × 0.4310 × 0.3830 |
| Bounding box (mm) | 370.00 × 431.00 × 383.00 |
| **Material & Appearance** | |
| Material | Aluminum_5052 |
| Appearance | Aluminum_Satin |
| Color (RGB 0-1) | (0.961, 0.961, 0.965) |
| Color (RGB 0-255) | (245, 245, 246) |
| **Per-body breakdown** | |
| Body 0: Body1 | mass=6049.020g, material=Aluminum_5052, inertia_src=api |
| Body 1: Body2 | mass=10558.169g, material=Aluminum_5052, inertia_src=api |

#### 🔧 COMPONENT: `link_2`

| Property | Value |
|----------|-------|
| Full path | `link_2:1` |
| Component name | link_2 |
| Depth | 0 |
| Path segments | link_2 |
| **Transforms** | |
| Global position (m) | (-0.597839, 2.067764, 1.312845) |
| Global position (mm) | (-597.84, 2067.76, 1312.85) |
| Local transform (m) | (-0.597839, 2.067764, 1.312845) |
| Assembly context depth | 0 |
| transform2 (m) | (-0.597839, 2.067764, 1.312845) |
| **Physical** | |
| Mass | 68.488930 kg (68488.930 g) |
| Volume | 1.124808e-02 m³ |
| Density | 6088.9 kg/m³ |
| Surface area | 1.651349e+00 m² |
| Body count | 18 |
| CoM (component-local, m) | (0.583876, -0.981779, 1.959855) |
| CoM (global, m) | (-0.013963, 1.085985, 3.272700) |
| CoM (global, mm) | (-13.96, 1085.98, 3272.70) |
| **Inertia at origin (kg·m²)** | |
| Ixx, Iyy, Izz | 3.320893e+02, 2.879733e+02, 9.148310e+01 |
| Ixy, Ixz, Iyz | 3.962835e+01, -7.852997e+01, 1.323325e+02 |
| **Inertia at CoM (kg·m²)** | |
| Ixx, Iyy, Izz | 3.005379e+00, 1.556594e+00, 2.118688e+00 |
| Ixy, Ixz, Iyz | 3.679510e-01, -1.572493e-01, 5.499449e-01 |
| Bounding box (m) | 0.4000 × 0.9101 × 0.5135 |
| Bounding box (mm) | 399.99 × 910.13 × 513.50 |
| **Material & Appearance** | |
| Material | Steel |
| Appearance | Steel_Satin |
| Color (RGB 0-1) | (0.627, 0.627, 0.627) |
| Color (RGB 0-255) | (160, 160, 160) |
| **Per-body breakdown** | |
| Body 0: Body1 | mass=1338.335g, material=Steel, inertia_src=api |
| Body 1: Body2 | mass=30324.868g, material=Steel, inertia_src=api |
| Body 2: Body3 | mass=3846.739g, material=Steel, inertia_src=api |
| Body 3: Body4 | mass=22710.745g, material=Steel, inertia_src=api |
| Body 4: Body5 | mass=9567.753g, material=Aluminum_5052, inertia_src=api |
| Body 5: Body6 | mass=700.490g, material=Aluminum_5052, inertia_src=api |
| Body 6: Body7 | mass=0.000g, material=Generic, inertia_src=api |
| Body 7: Body8 | mass=0.000g, material=Generic, inertia_src=api |
| Body 8: Body9 | mass=0.000g, material=Generic, inertia_src=api |
| Body 9: Body10 | mass=0.000g, material=Generic, inertia_src=api |
| Body 10: Body11 | mass=0.000g, material=Generic, inertia_src=api |
| Body 11: Body12 | mass=0.000g, material=Generic, inertia_src=api |
| Body 12: Body13 | mass=0.000g, material=Generic, inertia_src=api |
| Body 13: Body14 | mass=0.000g, material=Generic, inertia_src=api |
| Body 14: Body15 | mass=0.000g, material=Generic, inertia_src=api |
| Body 15: Body16 | mass=0.000g, material=Generic, inertia_src=api |
| Body 16: Body17 | mass=0.000g, material=Generic, inertia_src=api |
| Body 17: Body18 | mass=0.000g, material=Generic, inertia_src=api |

#### 🔧 COMPONENT: `link_3`

| Property | Value |
|----------|-------|
| Full path | `link_3:1` |
| Component name | link_3 |
| Depth | 0 |
| Path segments | link_3 |
| **Transforms** | |
| Global position (m) | (-0.538291, 1.095336, 0.801400) |
| Global position (mm) | (-538.29, 1095.34, 801.40) |
| Local transform (m) | (-0.538291, 1.095336, 0.801400) |
| Assembly context depth | 0 |
| transform2 (m) | (-0.538291, 1.095336, 0.801400) |
| **Physical** | |
| Mass | 53.427794 kg (53427.794 g) |
| Volume | 1.001225e-02 m³ |
| Density | 5336.2 kg/m³ |
| Surface area | 1.483115e+00 m² |
| Body count | 18 |
| CoM (component-local, m) | (0.445922, 0.154980, 1.026294) |
| CoM (global, m) | (-0.092368, 1.250316, 1.827694) |
| CoM (global, mm) | (-92.37, 1250.32, 1827.69) |
| **Inertia at origin (kg·m²)** | |
| Ixx, Iyy, Izz | 5.886654e+01, 6.804207e+01, 1.256248e+01 |
| Ixy, Ixz, Iyz | -3.867241e+00, -2.434720e+01, -8.321942e+00 |
| **Inertia at CoM (kg·m²)** | |
| Ixx, Iyy, Izz | 1.308890e+00, 1.143756e+00, 6.552839e-01 |
| Ixy, Ixz, Iyz | -1.749016e-01, 1.038759e-01, 1.760114e-01 |
| Bounding box (m) | 0.3765 × 0.4125 × 0.4650 |
| Bounding box (mm) | 376.50 × 412.50 × 465.00 |
| **Material & Appearance** | |
| Material | Aluminum_5052 |
| Appearance | Aluminum_Satin |
| Color (RGB 0-1) | (0.961, 0.961, 0.965) |
| Color (RGB 0-255) | (245, 245, 246) |
| **Per-body breakdown** | |
| Body 0: Body1 | mass=7382.333g, material=Aluminum_5052, inertia_src=api |
| Body 1: Body2 | mass=3033.851g, material=Steel_AISI_5210_517_H, inertia_src=api |
| Body 2: Body3 | mass=1532.470g, material=Aluminum_5052, inertia_src=api |
| Body 3: Body4 | mass=2031.207g, material=Aluminum_5052, inertia_src=api |
| Body 4: Body5 | mass=664.960g, material=Aluminum_5052, inertia_src=api |
| Body 5: Body6 | mass=3931.648g, material=Steel_AISI_5210_517_H, inertia_src=api |
| Body 6: Body7 | mass=378.196g, material=Aluminum_5052, inertia_src=api |
| Body 7: Body8 | mass=3047.773g, material=Steel, inertia_src=api |
| Body 8: Body9 | mass=2138.645g, material=Steel, inertia_src=api |
| Body 9: Body10 | mass=1037.254g, material=Aluminum_5052, inertia_src=api |
| Body 10: Body11 | mass=653.198g, material=Steel_AISI_5210_517_H, inertia_src=api |
| Body 11: Body12 | mass=22710.745g, material=Steel, inertia_src=api |
| Body 12: Body13 | mass=2488.332g, material=Steel, inertia_src=api |
| Body 13: Body14 | mass=144.326g, material=Steel, inertia_src=api |
| Body 14: Body15 | mass=2102.786g, material=Steel, inertia_src=api |
| Body 15: Body16 | mass=8.816g, material=Steel, inertia_src=api |
| Body 16: Body17 | mass=132.664g, material=Steel, inertia_src=api |
| Body 17: Body18 | mass=8.591g, material=Steel, inertia_src=api |

#### 🔧 COMPONENT: `link_4`

| Property | Value |
|----------|-------|
| Full path | `link_4:1` |
| Component name | link_4 |
| Depth | 0 |
| Path segments | link_4 |
| **Transforms** | |
| Global position (m) | (0.505294, -0.192616, 0.420209) |
| Global position (mm) | (505.29, -192.62, 420.21) |
| Local transform (m) | (0.505294, -0.192616, 0.420209) |
| Assembly context depth | 0 |
| transform2 (m) | (0.505294, -0.192616, 0.420209) |
| **Physical** | |
| Mass | 13.869957 kg (13869.957 g) |
| Volume | 4.489700e-03 m³ |
| Density | 3089.3 kg/m³ |
| Surface area | 8.100832e-01 m² |
| Body count | 9 |
| CoM (component-local, m) | (-0.146998, 0.711381, -0.354524) |
| CoM (global, m) | (0.358296, 0.518765, 0.065685) |
| CoM (global, mm) | (358.30, 518.77, 65.69) |
| **Inertia at origin (kg·m²)** | |
| Ixx, Iyy, Izz | 8.841004e+00, 2.439048e+00, 7.672761e+00 |
| Ixy, Ixz, Iyz | 1.450342e+00, -7.341018e-01, 3.498050e+00 |
| **Inertia at CoM (kg·m²)** | |
| Ixx, Iyy, Izz | 7.865492e-02, 3.960622e-01, 3.539815e-01 |
| Ixy, Ixz, Iyz | -6.146052e-05, -1.127820e-02, 2.367652e-05 |
| Bounding box (m) | 0.4850 × 0.1200 × 0.2180 |
| Bounding box (mm) | 485.00 × 120.00 × 218.00 |
| **Material & Appearance** | |
| Material | Aluminum_5052 |
| Appearance | Aluminum_Satin |
| Color (RGB 0-1) | (0.961, 0.961, 0.965) |
| Color (RGB 0-255) | (245, 245, 246) |
| **Per-body breakdown** | |
| Body 0: Body1 | mass=812.412g, material=Aluminum_5052, inertia_src=api |
| Body 1: Body2 | mass=2517.310g, material=Aluminum_5052, inertia_src=api |
| Body 2: Body3 | mass=6263.859g, material=Aluminum_5052, inertia_src=api |
| Body 3: Body4 | mass=325.107g, material=Aluminum_5052, inertia_src=api |
| Body 4: Body5 | mass=325.107g, material=Aluminum_5052, inertia_src=api |
| Body 5: Body6 | mass=724.636g, material=Aluminum_5052, inertia_src=api |
| Body 6: Body7 | mass=653.198g, material=Steel_AISI_5210_517_H, inertia_src=api |
| Body 7: Body8 | mass=2138.645g, material=Steel, inertia_src=api |
| Body 8: Body9 | mass=109.682g, material=Aluminum_5052, inertia_src=api |

#### 🔧 COMPONENT: `link_5`

| Property | Value |
|----------|-------|
| Full path | `link_5:1` |
| Component name | link_5 |
| Depth | 0 |
| Path segments | link_5 |
| **Transforms** | |
| Global position (m) | (0.159950, 1.262871, 0.347584) |
| Global position (mm) | (159.95, 1262.87, 347.58) |
| Local transform (m) | (0.159950, 1.262871, 0.347584) |
| Assembly context depth | 0 |
| transform2 (m) | (0.159950, 1.262871, 0.347584) |
| **Physical** | |
| Mass | 6.076851 kg (6076.851 g) |
| Volume | 9.929412e-04 m³ |
| Density | 6120.1 kg/m³ |
| Surface area | 1.555433e-01 m² |
| Body count | 4 |
| CoM (component-local, m) | (0.432748, 0.617595, 1.114799) |
| CoM (global, m) | (0.592698, 1.880466, 1.462383) |
| CoM (global, mm) | (592.70, 1880.47, 1462.38) |
| **Inertia at origin (kg·m²)** | |
| Ixx, Iyy, Izz | 9.902872e+00, 8.698896e+00, 3.491363e+00 |
| Ixy, Ixz, Iyz | -1.613987e+00, -2.930548e+00, -4.186868e+00 |
| **Inertia at CoM (kg·m²)** | |
| Ixx, Iyy, Izz | 3.284588e-02, 8.706801e-03, 3.549238e-02 |
| Ixy, Ixz, Iyz | 1.013041e-02, 1.089316e-03, -2.990907e-03 |
| Bounding box (m) | 0.1817 × 0.3697 × 0.1100 |
| Bounding box (mm) | 181.65 × 369.67 × 110.00 |
| **Material & Appearance** | |
| Material | Aluminum_5052 |
| Appearance | Aluminum_Satin |
| Color (RGB 0-1) | (0.961, 0.961, 0.965) |
| Color (RGB 0-255) | (245, 245, 246) |
| **Per-body breakdown** | |
| Body 0: Body1 | mass=598.483g, material=Aluminum_5052, inertia_src=api |
| Body 1: Body2 | mass=291.950g, material=Aluminum_5052, inertia_src=api |
| Body 2: Body3 | mass=3047.773g, material=Steel, inertia_src=api |
| Body 3: Body4 | mass=2138.646g, material=Steel, inertia_src=api |

#### 🔧 COMPONENT: `link_6`

| Property | Value |
|----------|-------|
| Full path | `link_6:1` |
| Component name | link_6 |
| Depth | 0 |
| Path segments | link_6 |
| **Transforms** | |
| Global position (m) | (-0.366982, 1.721656, 1.139605) |
| Global position (mm) | (-366.98, 1721.66, 1139.61) |
| Local transform (m) | (-0.366982, 1.721656, 1.139605) |
| Assembly context depth | 0 |
| transform2 (m) | (-0.366982, 1.721656, 1.139605) |
| **Physical** | |
| Mass | 0.362444 kg (362.444 g) |
| Volume | 1.352404e-04 m³ |
| Density | 2680.0 kg/m³ |
| Surface area | 3.668421e-02 m² |
| Body count | 4 |
| CoM (component-local, m) | (1.025496, -0.346310, 1.532201) |
| CoM (global, m) | (0.658514, 1.375347, 2.671806) |
| CoM (global, mm) | (658.51, 1375.35, 2671.81) |
| **Inertia at origin (kg·m²)** | |
| Ixx, Iyy, Izz | 8.953939e-01, 1.232864e+00, 4.250933e-01 |
| Ixy, Ixz, Iyz | 1.288629e-01, -5.692858e-01, 1.918973e-01 |
| **Inertia at CoM (kg·m²)** | |
| Ixx, Iyy, Izz | 1.036772e-03, 8.136221e-04, 4.637914e-04 |
| Ixy, Ixz, Iyz | 1.447867e-04, 2.105833e-04, -4.215088e-04 |
| Bounding box (m) | 0.0914 × 0.1680 × 0.1499 |
| Bounding box (mm) | 91.42 × 168.00 × 149.87 |
| **Material & Appearance** | |
| Material | Aluminum_5052 |
| Appearance | Aluminum_Satin |
| Color (RGB 0-1) | (0.961, 0.961, 0.965) |
| Color (RGB 0-255) | (245, 245, 246) |
| **Per-body breakdown** | |
| Body 0: Body1 | mass=186.645g, material=Aluminum_5052, inertia_src=api |
| Body 1: Body2 | mass=79.649g, material=Aluminum_5052, inertia_src=api |
| Body 2: Body3 | mass=45.760g, material=Aluminum_5052, inertia_src=api |
| Body 3: Body4 | mass=50.391g, material=Aluminum_5052, inertia_src=api |

## Joints

#### 🔧 Joint: `Revolute_13` (regular)

| Property | Value |
|----------|-------|
| Defining component | ASSEMBLY_URDF (ASSEMBLY URDF v1) |
| Suppressed | False |
| Motion type | revolute (enum=1) |
| Axis | (0.0000, -0.0000, 1.0000) |
| **Connections** | |
| Parent (occ2) | `base_link` |
| Parent path | `base_link:1` |
| Child (occ1) | `link_1` |
| Child path | `link_1:1` |
| **Geometry (all sources, raw cm)** | |
| geometryOrOriginOne | (-0.0000, -0.0000, 4.3500) |
| geometryOrOriginTwo | (-0.0000, -0.0000, 4.3500) |
| occ1.transform | (160.8231, 115.5643, -4.9897) ctx_depth=0 |
| occ1.global (assembled) | (160.8231, 115.5643, -4.9897) |
| occ2.transform | (0.0000, 0.0000, 0.0000) ctx_depth=0 |
| occ2.global (assembled) | (0.0000, 0.0000, 0.0000) |
| **Picked origin (m)** | (-0.000000, -0.000000, 0.043500) via `geometryOrOriginOne` |

#### 🔧 Joint: `Revolute_14` (regular)

| Property | Value |
|----------|-------|
| Defining component | ASSEMBLY_URDF (ASSEMBLY URDF v1) |
| Suppressed | False |
| Motion type | revolute (enum=1) |
| Axis | (-0.0000, 1.0000, 0.0000) |
| **Connections** | |
| Parent (occ2) | `link_2` |
| Parent path | `link_2:1` |
| Child (occ1) | `link_3` |
| Child path | `link_3:1` |
| **Geometry (all sources, raw cm)** | |
| geometryOrOriginOne | (-11.2873, 25.3499, 92.1625) |
| geometryOrOriginTwo | (-11.2873, 25.3499, 92.1625) |
| occ1.transform | (-53.8291, 109.5336, 80.1400) ctx_depth=0 |
| occ1.global (assembled) | (-53.8291, 109.5336, 80.1400) |
| occ2.transform | (-59.7839, 206.7764, 131.2845) ctx_depth=0 |
| occ2.global (assembled) | (-59.7839, 206.7764, 131.2845) |
| **Picked origin (m)** | (-0.112873, 0.253499, 0.921625) via `geometryOrOriginOne` |
| Rotation limits (rad) | [-1.9199, 0.9599] |

#### 🔧 Joint: `Revolute_2` (regular)

| Property | Value |
|----------|-------|
| Defining component | ASSEMBLY_URDF (ASSEMBLY URDF v1) |
| Suppressed | False |
| Motion type | revolute (enum=1) |
| Axis | (0.0000, -1.0000, -0.0000) |
| **Connections** | |
| Parent (occ2) | `link_1` |
| Parent path | `link_1:1` |
| Child (occ1) | `link_2` |
| Child path | `link_2:1` |
| **Geometry (all sources, raw cm)** | |
| geometryOrOriginOne | (-0.0001, 17.3000, 28.1500) |
| geometryOrOriginTwo | (-0.0001, 17.3000, 28.1500) |
| occ1.transform | (-59.7839, 206.7764, 131.2845) ctx_depth=0 |
| occ1.global (assembled) | (-59.7839, 206.7764, 131.2845) |
| occ2.transform | (160.8231, 115.5643, -4.9897) ctx_depth=0 |
| occ2.global (assembled) | (160.8231, 115.5643, -4.9897) |
| **Picked origin (m)** | (-0.000001, 0.173000, 0.281500) via `geometryOrOriginOne` |
| Rotation limits (rad) | [-1.7453, 1.3963] |

#### 🔧 Joint: `Revolute_4` (regular)

| Property | Value |
|----------|-------|
| Defining component | ASSEMBLY_URDF (ASSEMBLY URDF v1) |
| Suppressed | False |
| Motion type | revolute (enum=1) |
| Axis | (-1.0000, -0.0000, -0.0000) |
| **Connections** | |
| Parent (occ2) | `link_3` |
| Parent path | `link_3:1` |
| Child (occ1) | `link_4` |
| Child path | `link_4:1` |
| **Geometry (all sources, raw cm)** | |
| geometryOrOriginOne | (12.2128, 16.3854, 113.1625) |
| geometryOrOriginTwo | (12.2128, 16.3854, 113.1625) |
| occ1.transform | (50.5294, -19.2616, 42.0209) ctx_depth=0 |
| occ1.global (assembled) | (50.5294, -19.2616, 42.0209) |
| occ2.transform | (-53.8291, 109.5336, 80.1400) ctx_depth=0 |
| occ2.global (assembled) | (-53.8291, 109.5336, 80.1400) |
| **Picked origin (m)** | (0.122128, 0.163854, 1.131625) via `geometryOrOriginOne` |

#### 🔧 Joint: `Revolute_5` (regular)

| Property | Value |
|----------|-------|
| Defining component | ASSEMBLY_URDF (ASSEMBLY URDF v1) |
| Suppressed | False |
| Motion type | revolute (enum=1) |
| Axis | (-0.0000, 1.0000, -0.0000) |
| **Connections** | |
| Parent (occ2) | `link_4` |
| Parent path | `link_4:1` |
| Child (occ1) | `link_5` |
| Child path | `link_5:1` |
| **Geometry (all sources, raw cm)** | |
| geometryOrOriginOne | (53.2128, 9.3356, 113.1625) |
| geometryOrOriginTwo | (53.2128, 9.3356, 113.1625) |
| occ1.transform | (15.9950, 126.2871, 34.7584) ctx_depth=0 |
| occ1.global (assembled) | (15.9950, 126.2871, 34.7584) |
| occ2.transform | (50.5294, -19.2616, 42.0209) ctx_depth=0 |
| occ2.global (assembled) | (50.5294, -19.2616, 42.0209) |
| **Picked origin (m)** | (0.532128, 0.093356, 1.131625) via `geometryOrOriginOne` |
| Rotation limits (rad) | [-2.7053, 0.2618] |

#### 🔧 Joint: `Revolute_6` (regular)

| Property | Value |
|----------|-------|
| Defining component | ASSEMBLY_URDF (ASSEMBLY URDF v1) |
| Suppressed | False |
| Motion type | revolute (enum=1) |
| Axis | (0.3420, 0.0000, -0.9397) |
| **Connections** | |
| Parent (occ2) | `link_5` |
| Parent path | `link_5:1` |
| Child (occ1) | `link_6` |
| Child path | `link_6:1` |
| **Geometry (all sources, raw cm)** | |
| geometryOrOriginOne | (63.7641, 15.3356, 84.1730) |
| geometryOrOriginTwo | (63.7641, 15.3356, 84.1730) |
| occ1.transform | (-36.6982, 172.1656, 113.9605) ctx_depth=0 |
| occ1.global (assembled) | (-36.6982, 172.1656, 113.9605) |
| occ2.transform | (15.9950, 126.2871, 34.7584) ctx_depth=0 |
| occ2.global (assembled) | (15.9950, 126.2871, 34.7584) |
| **Picked origin (m)** | (0.637641, 0.153356, 0.841730) via `geometryOrOriginOne` |

## Quick Comparison Table

Compare these values with Fusion 360 Properties panel (right-click → Properties).

| Component | Mass (g) | World X,Y,Z (mm) | CoM X,Y,Z (mm) | Material |
|-----------|----------|-------------------|-----------------|----------|
| base_link | 116342.929 | (0.00, 0.00, 0.00) | (-0.05, -133.47, -89.60) | Steel_AISI_5210_517_H |
| link_1 | 16607.189 | (1608.23, 1155.64, -49.90) | (-0.00, 1334.45, 1019.48) | Aluminum_5052 |
| link_2 | 68488.930 | (-597.84, 2067.76, 1312.85) | (-13.96, 1085.98, 3272.70) | Steel |
| link_3 | 53427.794 | (-538.29, 1095.34, 801.40) | (-92.37, 1250.32, 1827.69) | Aluminum_5052 |
| link_4 | 13869.957 | (505.29, -192.62, 420.21) | (358.30, 518.77, 65.69) | Aluminum_5052 |
| link_5 | 6076.851 | (159.95, 1262.87, 347.58) | (592.70, 1880.47, 1462.38) | Aluminum_5052 |
| link_6 | 362.444 | (-366.98, 1721.66, 1139.61) | (658.51, 1375.35, 2671.81) | Aluminum_5052 |

## Joint Origins Comparison

All origins shown in multiple coordinate systems for debugging.

| Joint | Source | Origin (cm, raw) | Origin (m, picked) | Motion | Axis |
|-------|--------|------------------|-------------------|--------|------|
| Revolute_13 | geometryOrOriginOne | goo1(-0.00, -0.00, 4.35) | (-0.0000, -0.0000, 0.0435) | revolute | (0.0, -0.0, 1.0) |
| Revolute_14 | geometryOrOriginOne | goo1(-11.29, 25.35, 92.16) | (-0.1129, 0.2535, 0.9216) | revolute | (-0.0, 1.0, 0.0) |
| Revolute_2 | geometryOrOriginOne | goo1(-0.00, 17.30, 28.15) | (-0.0000, 0.1730, 0.2815) | revolute | (0.0, -1.0, -0.0) |
| Revolute_4 | geometryOrOriginOne | goo1(12.21, 16.39, 113.16) | (0.1221, 0.1639, 1.1316) | revolute | (-1.0, -0.0, -0.0) |
| Revolute_5 | geometryOrOriginOne | goo1(53.21, 9.34, 113.16) | (0.5321, 0.0934, 1.1316) | revolute | (-0.0, 1.0, -0.0) |
| Revolute_6 | geometryOrOriginOne | goo1(63.76, 15.34, 84.17) | (0.6376, 0.1534, 0.8417) | revolute | (0.3, 0.0, -0.9) |
