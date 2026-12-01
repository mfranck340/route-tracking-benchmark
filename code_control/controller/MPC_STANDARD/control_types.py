class ControlPose:
    """
    A class representing a pose in 3D space with orientation.

    This class is used for storing and manipulating position and orientation data
    for control algorithms.

    Attributes:
        x (float): The x-coordinate in the world frame (default: 0).
        y (float): The y-coordinate in the world frame (default: 0).
        z (float): The z-coordinate in the world frame (default: 0).
        o (float): The orientation in radians (default: 0).
        tramo (int): The current road segment identifier (default: 0).
        u (float): The longitudinal progress parameter along a path (default: 0).
    """
    
    def __init__(self, x: float = 0, y: float = 0, z: float = 0, o: float = 0) -> None:
        """
        Initialize a ControlPose instance.

        Args:
            x (float, optional): The x-coordinate. Defaults to 0.
            y (float, optional): The y-coordinate. Defaults to 0.
            z (float, optional): The z-coordinate. Defaults to 0.
            o (float, optional): The orientation in radians. Defaults to 0.
        """
        self.x = x
        self.y = y
        self.z = z
        self.o = o

        self.tramo = 0
        self.u = 0

class ControlVel:
    """
    Class representing velocity control with linear and angular components.
    """
    def __init__(self, v: float = 0, w: float = 0) -> None:
        """
        Initialize velocity control with linear and angular velocity.
        
        Args:
            v (float): Linear velocity. Default is 0.
            w (float): Angular velocity. Default is 0.
        """
        self.v: float = v  # Linear velocity
        self.w: float = w  # Angular velocity

