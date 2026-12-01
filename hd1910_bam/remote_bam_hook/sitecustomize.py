from bam.feetech.actuator import STS3215Actuator
from bam.parameter import Parameter
from bam.testbench import Pendulum
from bam.actuators import actuators


class HD1910Actuator(STS3215Actuator):
    """HD1910M approximation based on BAM's Feetech position-controlled model."""

    def __init__(self, testbench_class=Pendulum):
        super().__init__(testbench_class)
        self.vin = 4.9
        self.kp = 32

        # HD1910M was recorded around 4.9 V with a similar Feetech serial position loop.
        # We keep the STS3215 control structure and let BAM refit the physical parameters.
        self.default_max_velocity = (3400 * 2 * 3.141592653589793) / 4096

    def initialize(self):
        super().initialize()

        # Broaden the search a bit around lighter low-voltage hardware.
        self.model.kt = Parameter(0.45, 0.02, 2.5)
        self.model.R = Parameter(4.0, 0.1, 20.0)
        self.model.armature = Parameter(0.00008, 0.000005, 0.04)
        self.model.max_velocity = Parameter(
            self.default_max_velocity,
            0.1 * self.default_max_velocity,
            10.0 * self.default_max_velocity,
        )


actuators["hd1910"] = lambda: HD1910Actuator(Pendulum)
