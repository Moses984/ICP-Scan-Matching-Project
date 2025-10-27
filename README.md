# ICP-Scan-Matching-Project
This project is a from-scratch implementation of the Iterative Closest Point (ICP) algorithm, a fundamental component of robotic localization and SLAM.

Given two 2D laser scans (a "reference" scan and an unaligned "current" scan), this algorithm iteratively calculates the optimal rotation and translation to perfectly align them. The core logic uses knnsearch for nearest-neighbor matching and Singular Value Decomposition (SVD) to estimate the transformation.

The script was developed in MATLAB for the "Intelligent Robots and Applications for Smart Factories" course at Kumoh National Institute of Technology and successfully validated on multiple datasets.
Presentation Link can be found here; https://youtu.be/rCuThHE4SDQ
