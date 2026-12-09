<div align="center">
  <img src="doc/.assets/banner.png" alt="ELARA: Efficient Lie-group Algorithms for Flexible Robot Analysis and Control" style="width:100%;height:auto;max-width:100%;"/>
</div>

[![View ELARA - Flexible Robot Simulation and Control Toolbox on File Exchange](https://www.mathworks.com/matlabcentral/images/matlab-file-exchange.svg)](https://www.mathworks.com/matlabcentral/fileexchange/183990-elara-flexible-robot-simulation-and-control-toolbox)
[![MATLAB](https://img.shields.io/badge/language-MATLAB-blue.svg)](https://www.mathworks.com/products/matlab.html)
[![License](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![MATLAB Version](https://img.shields.io/badge/MATLAB-R2025b%2B-blue)
![GitHub Repo stars](https://img.shields.io/github/stars/ELARA-Toolbox/ELARA?style=social)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.22111165.svg)](https://doi.org/10.5281/zenodo.22111165)

# ELARA Simulation and Optimal Control Toolbox

ELARA, short for **Efficient Lie-group Algorithms for Flexible Robotic Analysis and Control**, is a MATLAB toolbox for the simulation and optimal control of robotic multibody systems consisting of rigid and highly flexible links.
It combines Lie-group kinematics on SE(3), rigid multibody dynamics, geometrically exact beam models, structure-preserving variational integration, and CasADi-based direct optimal control.

<p align="center">
  <img src="doc/.assets/example-videos/example-1.gif" width="21.14%" alt="Simulation example 1"/>
  <img src="doc/.assets/example-videos/example-2.gif" width="29.62%" alt="Simulation example 2"/>
  <img src="doc/.assets/example-videos/example-3.gif" width="24.36%" alt="Simulation example 3"/>
  <img src="doc/.assets/example-videos/example-4.gif" width="18.88%" alt="Optimal Control example 1"/>
</p>

<p align="center">
  <img src="doc/.assets/example-videos/example-5.gif" width="11.81%" alt="Optimal Control example 2"/>
  <img src="doc/.assets/example-videos/example-6.gif" width="20.52%" alt="Optimal Control example 3"/>
  <img src="doc/.assets/example-videos/example-peter-tr.gif" width="23.90%" alt="PETER tracking"/>
  <img src="doc/.assets/example-videos/example-peter-val.jpg" width="37.88%" alt="PETER validation"/>
</p>

## Features

- Supports rigid-flexible multibody systems with open-tree kinematics consisting of rigid links, flexible beam links, and one-DoF revolute or finite-pitch screw joints
- Actuation via actuated screw joints or tendon actuation for continuum manipulators
- Analytic kinematics and differential kinematics on SE(3), including forward kinematics, geometric Jacobians, and derivatives of Jacobians
- Time integration using a highly efficient Lie-group variational integrator or any standard ODE solver through a general interface (including all MATLAB ODE solvers)
- CasADi-backed symbolic implementation for direct optimal control
- Direct optimal control with various time discretizations, including variational DMOC, Runge-Kutta (2nd and 4th order), and implicit-midpoint discretizations
- Extensive plotting, visualization, and animation functionality
- Optional MEX implementations of performance-critical simulation functions through MATLAB Coder

## Requirements

- MATLAB `R2025b` or later

Optional dependencies:

- CasADi for MATLAB: required for optimal control or other optimization-related tasks (tested with version `3.8.2`)
- MATLAB Coder and a supported C++ compiler for optional MEX generation
- Signal Processing Toolbox for standalone SO(3)/SE(3) exponential-map utilities and their differentials, which use `sinc`, and the corresponding tests
- Symbolic Math Toolbox for tendon-path derivatives
- Robotics System Toolbox and Optimization Toolbox for selected helpers and examples; see the [documentation](elara-toolbox/doc/index.md#requirements-and-setup) for feature-level details

### Toolbox Installation

There are several convenient ways to install ELARA:

- MATLAB Add-On Explorer (recommended): ELARA can be found by searching for its name and selecting **Install**. The same installation is available through [MATLAB File Exchange](https://www.mathworks.com/matlabcentral/fileexchange/183990-elara-flexible-robot-simulation-and-control-toolbox).
- Packaged toolbox file: download the toolbox file `elara-toolbox.mltbx` from the release page, then double-click on it or run `matlab.addons.install("elara-toolbox.mltbx")`.
- Local repository clone: Clone or download the repository, and add the folder `elara-toolbox` (including its subfolders) to the MATLAB path.

### Optional Components

- For optimal control, install CasADi from <https://web.casadi.org/> and add it to the MATLAB path
- For MEX generation, install a compatible C++ compiler and set up MATLAB Coder using `mex -setup C++`

### Verify Installation and Compile MEX Functions

1. In the MATLAB Command Window, run `elara.setup` to validate the toolbox installation and its optional components.
2. With MATLAB Coder and a compatible C++ compiler available, `elara.build` compiles the performance-critical functions into the `elara.mex` namespace.
3. Run `elara.setup` again to verify that the MEX functions are available. The toolbox will then automatically use functions such as `elara.mex.integrateVIBroyden_mex` instead of their MATLAB implementations.

## Getting Started

A [live quick-start guide](elara-toolbox/doc/GettingStarted.mlx) explains the installation steps and core functionality.

The `examples` folder contains several simulation and optimal-control examples for mechanical systems.

#### Simulation Examples

The simulation examples demonstrate the standard workflow for simulating the dynamic behavior of mechanical systems:

1. Define the system's individual links using an array of `elara.RigidLink` and `elara.FlexibleLink` objects.
2. Create an `elara.Simulation` object that handles the complete simulation workflow.
   The simulation object contains an `elara.SystemNum` object assembled from the links that represents the complete multibody system.
3. Configure initial conditions, inputs, gravity, and the final time in the simulation object's `parameters` field.
4. Select an integrator such as `elara.integration.VIBroyden` or `elara.integration.ODEDirect`.
5. Run `simulateSystem`, and then use the plotting or animation helpers for post-processing.

#### Optimal-Control Examples

The optimal-control examples demonstrate:

1. Creating an `elara.ocp.Problem` object, which holds the system definition and all parameters of the optimal control problem.
2. Using the symbolic system object `elara.SystemSym` within CasADi.
3. Selecting an OCP discretization such as `elara.ocp.DiscretizationVI` or `elara.ocp.DiscretizationRK`.
4. Initializing the NLP solver with the `initSolver` method.
5. Solving with the `solve` method and post-processing the resulting trajectory.


## Documentation

Details on the toolbox can be found in its documentation:

* [Getting Started](elara-toolbox/doc/index.md)
* [Defining Multibody Systems](elara-toolbox/doc/system_definition.md)
* [Running Numerical Simulations](elara-toolbox/doc/simulation.md)
   * [Choosing an Integration Method](elara-toolbox/doc/integration.md)
* [Solving Optimal-Control Problems](elara-toolbox/doc/optimal_control.md)
   * [Choosing an OCP Discretization](elara-toolbox/doc/ocp_discretization.md)
* [Visualizing Systems and Results](elara-toolbox/doc/visualization.md)

The documentation is also available in the MATLAB documentation viewer.
To access it, open the documentation (e.g., by typing `doc`) and select `Supplemental Software`.


## Citation

Research making use of the ELARA toolbox may cite the following papers:

**BibTeX:**

```bibtex
@article{HK24,
  title = {Relative-Kinematic Formulation of Geometrically Exact Beam Dynamics Based on {{Lie}} Group Variational Integrators},
  author = {Herrmann, Maximilian and Kotyczka, Paul},
  year = 2024,
  month = dec,
  journal = {Computer Methods in Applied Mechanics and Engineering},
  volume = {432},
  pages = {117367},
  issn = {00457825},
  doi = {10.1016/j.cma.2024.117367},
}
@inproceedings{HPK26,
  title = {Discrete {{Geometric Modeling}} and {{Extended State Estimation}} of {{Continuum Robots}}},
  booktitle = {IFAC World Congress},
  author = {Herrmann, Maximilian and Pfeiffer, Leander and Kotyczka, Paul},
  year = 2026,
  address = {Busan},
  }
```

**APA:**

> Herrmann, M., & Kotyczka, P. (2024). Relative-kinematic formulation of geometrically exact beam dynamics based on Lie group variational integrators. Computer Methods in Applied Mechanics and Engineering, 432, 117367. https://doi.org/10.1016/j.cma.2024.117367

> Herrmann, M., Pfeiffer, L., & Kotyczka, P. (2026). Discrete Geometric Modeling and Extended State Estimation of Continuum Robots. IFAC World Congress.

The complete toolbox is also archived on Zenodo and can be cited with the DOI [10.5281/zenodo.22111165](https://doi.org/10.5281/zenodo.22111165).
This also makes it possible to reference specific toolbox versions.

## License

This project is licensed under the MIT License; see [LICENSE](LICENSE) for details.

Third-party components in `elara-toolbox/third-party/` are redistributed under their respective licenses.
This currently includes:

- `vert2lcon.m` from Matt Jacobson's [N-dimensional Convex Polyhedra](https://www.mathworks.com/matlabcentral/fileexchange/30892-analyze-n-dimensional-convex-polyhedra) package on MATLAB File Exchange. Included version: 1.9.0.2.

## Authors

- Maximilian Herrmann (TUM, Chair of Automatic Control)
- Leander Pfeiffer (TUM, Chair of Automatic Control)

The core toolbox was developed by Maximilian Herrmann. Leander Pfeiffer provided feedback and contributions during the final development stages.
Philipp Tarbiat, Tobias Farger, and Akash Cheriath also contributed feedback and code snippets during their student projects at the chair.
These contributions are marked in the comments.

## Projects using ELARA

- [LGVI Multibody Experiments](https://github.com/mherrmann21/LGVI-Multibody-Experiments)
- [PETER - Experimental Validation & Optimal Control](https://github.com/mherrmann21/PETER-Experimental-Validation-Control)

## Developer Documentation

- For a release, the toolbox is packaged with the script `tools/packageToolbox.m`, which creates `elara-toolbox/elara-toolbox.mltbx`.
The version number in the script must be incremented manually.

- HTML documentation is generated from the markdown source files under `elara-toolbox/doc` using [MATLAB DocMaker](https://github.com/mathworks/docmaker/tree/master) (tested with version 0.8), which must be installed on the system.
Run `tools/buildDocs.m` to build the HTML files.
The build copies the MathJax `boldsymbol` extension from `elara-toolbox/doc/third-party/mathjax` into the generated documentation resources.
Commit the generated HTML and resources, including the extension, so users can view the documentation without installing DocMaker or rebuilding it.

- Custom assertions, errors, and warnings use condition-based identifiers under `elara:`. Reuse an existing identifier for the same condition across numeric/symbolic implementations and integrators; the message may provide context for each call site. Keep identifiers as literal strings so code-generated kernels do not require runtime identifier lookups. MATLAB's own validator and warning-control identifiers retain their `MATLAB:` namespace.

## Contact & Support

For questions, issues, or feature requests:

- Open an issue on GitHub
- Contact [Maximilian Herrmann](mailto:maximilian.herrmann@tum.de) or [Leander Pfeiffer](mailto:leander.pfeiffer@tum.de)
