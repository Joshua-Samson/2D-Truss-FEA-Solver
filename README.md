# 2D Truss Structural Analyzer (Direct Stiffness Method)

A Python-based Finite Element Analysis (FEA) solver for 2D pin-jointed trusses. Built from first principles using matrix structural analysis to compute nodal displacements, internal member forces, elongations, and support reactions.

![Warren Bridge Truss Output](warren_truss_plot.png)

### Sample Output (7-Bar Warren Bridge Truss)
```text
--- Internal Forces and Elongation of Nodes ---
+---------------+-------------------+-------------+--------------+
| Member Name   |   Force Magnitude | Nature      |   Elongation |
+===============+===================+=============+==============+
| A             |          17833.3  | Tension     |  0.000178333 |
+---------------+-------------------+-------------+--------------+
| B             |          14833.3  | Tension     |  0.000148333 |
+---------------+-------------------+-------------+--------------+
| C             |          21332.8  | Compression | -0.000192292 |
+---------------+-------------------+-------------+--------------+
| D             |           9314.34 | Tension     |  8.39583e-05 |
+---------------+-------------------+-------------+--------------+
| E             |          14722.7  | Tension     |  0.000132708 |
+---------------+-------------------+-------------+--------------+
| F             |          26741.2  | Compression | -0.000241042 |
+---------------+-------------------+-------------+--------------+
| G             |          23000    | Compression | -0.00023     |
+---------------+-------------------+-------------+--------------+

--- Displacements of Nodes ---
+---------------------+----------------------+------------------+
| Degree of Freedom   | Displacement Value   |   Reaction Force |
+=====================+======================+==================+
| Node 1 (X)          | 0.000000 m           |  -6000           |
+---------------------+----------------------+------------------+
| Node 1 (Y)          | 0.000000 m           |  17750           |
+---------------------+----------------------+------------------+
| Node 2 (X)          | 0.000178 m           |      0           |
+---------------------+----------------------+------------------+
| Node 2 (Y)          | -0.000653 m          |     -3.63798e-12 |
+---------------------+----------------------+------------------+
| Node 3 (X)          | 0.000327 m           |      0           |
+---------------------+----------------------+------------------+
| Node 3 (Y)          | 0.000000 m           |  22250           |
+---------------------+----------------------+------------------+
| Node 4 (X)          | 0.000330 m           |     -1.09139e-11 |
+---------------------+----------------------+------------------+
| Node 4 (Y)          | -0.000451 m          |      9.09495e-12 |
+---------------------+----------------------+------------------+
| Node 5 (X)          | 0.000100 m           |      1.45519e-11 |
+---------------------+----------------------+------------------+
| Node 5 (Y)          | -0.000441 m          |      0           |
+---------------------+----------------------+------------------+
```
*(Cross-sectional area = 0.002 m² and Young's Modulus = 200 GPa)*

## Key Features
* **Direct Stiffness Method Engine:** Builds element stiffness matrices using member length (`L`), cross-sectional area (`A`), Young's modulus (`E`), and direction cosines (`cos θ`, `sin θ`), assembling them into a global stiffness matrix using Numpy (`[K]{U} = {F}`).
* **Support Boundary Conditions:** Supports Pinned joints, Roller moving in X direction (X-Rollers) and Y-direction (Y-Rollers), and Free nodes by partitioning constrained degrees of freedom.
* **Automated Post-Processing:** Computes member elongations (`ΔL`), defines force nature (Tension, Compression, Zero-Force Members) and verifies global equilibrium (`[R] = [K]{U} - {F}`).
* **Automated Vector Visualization:** Renders truss geometry, node IDs, and dynamically scaled horizontal/vertical external load vectors using Matplotlib.

## Installation & Usage
1. Clone the repository:
   ```
   git clone https://github.com/Joshua-Samson/2D-Truss-FEA-Solver.git
   cd 2D-Truss-FEA-Solver
   ```
2. Install required dependencies:
   ```
   pip install -r requirements.txt
   ```
3. Run the solver:
   ```
   python 2DTrussSolver.py
   ```

## Verification & Validation
To ensure numerical accuracy, the solver was benchmarked against analytical structural mechanics solutions across three classical structural mechanics benchmarks:

1. **2-Bar Inclined Truss (Statically Determinate):** Verified local-to-global coordinate transformations (`cos θ`, `sin θ`), axial elongations, and tension/compression sign conventions.
2. **5-Bar King-Post Roof Truss (Zero-Force Member Detection):** Validated single-degree-of-freedom roller constraints and floating-point tolerance filtering to isolate the unloaded central king post.
3. **5-Bar Cross-Braced & 7-Bar Warren Trusses (Statically Indeterminate & Multi-Load):** Confirmed global stiffness matrix assembly (`[K]{U} = {F}`) on internally redundant and multi-bay structures under combined multi-axis loads, verified via reaction force equilibrium.
