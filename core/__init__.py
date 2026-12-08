"""Core abstractions for robot arm motion planning.

This package provides the fundamental building blocks. Import them from their modules:
- core.robot_model: RobotModel (abstract interface for any robot arm), UR5RobotModel
- core.state_space: JointStateSpace (configuration space operations)
- core.collision_manager: CollisionManager, ShapeCollisionManager and the obstacle shapes
- core.kinematics: URDF forward kinematics and UR-family closed-form inverse kinematics
"""
