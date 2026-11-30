# 2D Truss Structural Analyzer (Direct Stiffness Method)

A Python-based Finite Element Analysis (FEA) solver for 2D pin-jointed trusses. Built from first principles using matrix structural analysis to compute nodal displacements, internal member forces, elongations, and support reactions.

![Warren Bridge Truss Output](warren_truss_plot.png)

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
   pip install -r required_modules.txt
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
