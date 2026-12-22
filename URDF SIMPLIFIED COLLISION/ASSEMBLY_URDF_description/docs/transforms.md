# Transformation Matrices - ASSEMBLY_URDF

Homogeneous transformation matrices between consecutive frames.
Convention: URDF RPY (XYZ extrinsic / ZYX intrinsic).

## Notation

### Frames

| Index | Link |
|-------|------|
| $L_{0}$ | base_link |
| $L_{1}$ | link_1 |
| $L_{2}$ | link_2 |
| $L_{3}$ | link_3 |
| $L_{4}$ | link_4 |
| $L_{5}$ | link_5 |
| $L_{6}$ | link_6 |

### Joint Variables

| Variable | Joint | Type | From | To |
|----------|-------|------|------|----|
| $q_{1}$ | Revolute_13 | continuous (rad) | $L_{0}$ | $L_{1}$ |
| $q_{2}$ | Revolute_2 | revolute (rad) | $L_{1}$ | $L_{2}$ |
| $q_{3}$ | Revolute_14 | revolute (rad) | $L_{2}$ | $L_{3}$ |
| $q_{4}$ | Revolute_4 | continuous (rad) | $L_{3}$ | $L_{4}$ |
| $q_{5}$ | Revolute_5 | revolute (rad) | $L_{4}$ | $L_{5}$ |
| $q_{6}$ | Revolute_6 | continuous (rad) | $L_{5}$ | $L_{6}$ |

Shorthand: $c_i = \cos(q_i)$, $s_i = \sin(q_i)$

### Kinematic Tree

```
L0: base_link
  +-- [continuous] Revolute_13 (q1)
      L1: link_1
        +-- [revolute] Revolute_2 (q2)
            L2: link_2
              +-- [revolute] Revolute_14 (q3)
                  L3: link_3
                    +-- [continuous] Revolute_4 (q4)
                        L4: link_4
                          +-- [revolute] Revolute_5 (q5)
                              L5: link_5
                                +-- [continuous] Revolute_6 (q6)
                                    L6: link_6
```

## Transforms

## Revolute_13

$L_{0}$ **base_link** -> $L_{1}$ **link_1** (continuous)
  Variable: $q_{1}$

- **origin xyz**: (0, 0, 0.0435) m
- **origin rpy**: (0, 0, 0) rad
- **axis**: (0, 0, 1)

### Local Transform

$$
T^{0}_{1}(q_{1}) = \begin{bmatrix}
c_{1} & -s_{1} & 0 & 0 \\
s_{1} & c_{1} & 0 & 0 \\
0 & 0 & 1 & 0.0435 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

---

## Revolute_2

$L_{1}$ **link_1** -> $L_{2}$ **link_2** (revolute)
  Variable: $q_{2}$

- **origin xyz**: (-0.000001, 0.173, 0.238) m
- **origin rpy**: (1.570796, 0, 0.000004) rad
- **axis**: (0, 0, 1)
- **limits**: [-1.745329, 1.396263] rad ([-100deg, 80deg])

### Local Transform

$T^{1}_{2}(q_{2}) = T_{fixed} \cdot R_{axis}(q_{2})$ where:

$$
T_{fixed} = \begin{bmatrix}
1 & 0 & 0.000004 & -0.000001 \\
0.000004 & 0 & -1 & 0.173 \\
0 & 1 & 0 & 0.238 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

$$
R_{axis}(q_{2}) = \begin{bmatrix}
c_{2} & -s_{2} & 0 & 0 \\
s_{2} & c_{2} & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

---

## Revolute_14

$L_{2}$ **link_2** -> $L_{3}$ **link_3** (revolute)
  Variable: $q_{3}$

- **origin xyz**: (-0.112871, 0.640125, -0.0805) m
- **origin rpy**: (-3.141593, 0, 0) rad
- **axis**: (0, 0, 1)
- **limits**: [-1.919862, 0.959931] rad ([-110deg, 55deg])

### Local Transform

$T^{2}_{3}(q_{3}) = T_{fixed} \cdot R_{axis}(q_{3})$ where:

$$
T_{fixed} = \begin{bmatrix}
1 & 0 & 0 & -0.112871 \\
0 & -1 & 0 & 0.640125 \\
0 & 0 & -1 & -0.0805 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

$$
R_{axis}(q_{3}) = \begin{bmatrix}
c_{3} & -s_{3} & 0 & 0 \\
s_{3} & c_{3} & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

---

## Revolute_4

$L_{3}$ **link_3** -> $L_{4}$ **link_4** (continuous)
  Variable: $q_{4}$

- **origin xyz**: (0.235, -0.21, -0.089646) m
- **origin rpy**: (-1.570796, 1.570794, 1.570796) rad
- **axis**: (0, 0, 1)

### Local Transform

$T^{3}_{4}(q_{4}) = T_{fixed} \cdot R_{axis}(q_{4})$ where:

$$
T_{fixed} = \begin{bmatrix}
0 & 0 & -1 & 0.235 \\
0.000003 & -1 & 0 & -0.21 \\
-1 & -0.000003 & 0 & -0.089646 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

$$
R_{axis}(q_{4}) = \begin{bmatrix}
c_{4} & -s_{4} & 0 & 0 \\
s_{4} & c_{4} & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

---

## Revolute_5

$L_{4}$ **link_4** -> $L_{5}$ **link_5** (revolute)
  Variable: $q_{5}$

- **origin xyz**: (0.0705, 0, -0.41) m
- **origin rpy**: (3.14159, 1.570796, 0) rad
- **axis**: (0, 0, 1)
- **limits**: [-2.70526, 0.261799] rad ([-155deg, 15deg])

### Local Transform

$T^{4}_{5}(q_{5}) = T_{fixed} \cdot R_{axis}(q_{5})$ where:

$$
T_{fixed} = \begin{bmatrix}
0 & 0.000003 & -1 & 0.0705 \\
0 & -1 & -0.000003 & 0 \\
-1 & 0 & 0 & -0.41 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

$$
R_{axis}(q_{5}) = \begin{bmatrix}
c_{5} & -s_{5} & 0 & 0 \\
s_{5} & c_{5} & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

---

## Revolute_6

$L_{5}$ **link_5** -> $L_{6}$ **link_6** (continuous)
  Variable: $q_{6}$

- **origin xyz**: (0.105513, 0.289895, 0.06) m
- **origin rpy**: (-1.570796, 0.000004, -0.349066) rad
- **axis**: (0, 0, 1)

### Local Transform

$T^{5}_{6}(q_{6}) = T_{fixed} \cdot R_{axis}(q_{6})$ where:

$$
T_{fixed} = \begin{bmatrix}
0.939693 & -0.000004 & 0.34202 & 0.105513 \\
-0.34202 & 0.000001 & 0.939693 & 0.289895 \\
-0.000004 & -1 & 0 & 0.06 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

$$
R_{axis}(q_{6}) = \begin{bmatrix}
c_{6} & -s_{6} & 0 & 0 \\
s_{6} & c_{6} & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

---

## Global Transform Chains

Transform from root $L_0$ to any link, as product of local transforms along the kinematic chain.

$$T^{0}_{2} = T^{0}_{1}(q_{1}) \cdot T^{1}_{2}(q_{2})\quad (L_0 \to L_{2}: \text{link_2})$$

$$T^{0}_{3} = T^{0}_{1}(q_{1}) \cdot T^{1}_{2}(q_{2}) \cdot T^{2}_{3}(q_{3})\quad (L_0 \to L_{3}: \text{link_3})$$

$$T^{0}_{4} = T^{0}_{1}(q_{1}) \cdot T^{1}_{2}(q_{2}) \cdot T^{2}_{3}(q_{3}) \cdot T^{3}_{4}(q_{4})\quad (L_0 \to L_{4}: \text{link_4})$$

$$T^{0}_{5} = T^{0}_{1}(q_{1}) \cdot T^{1}_{2}(q_{2}) \cdot T^{2}_{3}(q_{3}) \cdot T^{3}_{4}(q_{4}) \cdot T^{4}_{5}(q_{5})\quad (L_0 \to L_{5}: \text{link_5})$$

$$T^{0}_{6} = T^{0}_{1}(q_{1}) \cdot T^{1}_{2}(q_{2}) \cdot T^{2}_{3}(q_{3}) \cdot T^{3}_{4}(q_{4}) \cdot T^{4}_{5}(q_{5}) \cdot T^{5}_{6}(q_{6})\quad (L_0 \to L_{6}: \text{link_6})$$

