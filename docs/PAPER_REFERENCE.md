# Scientific reference

## Primary paper

R. Solea, A. Filipescu and U. Nunes, "Sliding-Mode Control for Trajectory-Tracking of a Wheeled Mobile Robot in Presence of Uncertainties," Proceedings of the 7th Asian Control Conference (ASCC), 2009, pp. 1701–1706.

- IEEE document number: 5276210
- ResearchGate record: https://www.researchgate.net/publication/224598808_Sliding-mode_control_for_trajectory-tracking_of_a_Wheeled_Mobile_Robot_in_presence_of_uncertainties

## Implementation rule

The controller equations, assumptions, parameter values and stability argument must be transcribed and checked against the paper before implementation. Do not substitute a generic sliding-mode controller and label it as the paper's method.

## Platform adaptation

The paper's robot model and control inputs must be compared with the TurtleBot3 Burger model. Any conversion from the paper's dynamic inputs to the ROS 2 velocity interface must be derived, documented and validated separately. Platform adaptation must not silently alter the control law.

## Validation scenarios

1. Initial-condition recovery: start away from the reference trajectory and evaluate convergence.
2. Disturbance rejection: apply a bounded physical disturbance in simulation and evaluate recovery.
3. Parameter uncertainty: vary selected physical model parameters and compare tracking performance.

## Open item

Obtain and verify the complete paper PDF, including equations, parameter tables, and experimental setup, before coding the paper-specific control law.
