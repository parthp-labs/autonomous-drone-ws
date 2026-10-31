class MockFlightController:
    def __init__(self):
        self.active_velocity = (0.0,) * 6
        self.command_active = False

        self.attitude_rpy = (0.0, 0.0, 0.0)
        self.flight_mode = 'MOCK'

    def accept_velocity(self, command_values):
        self.active_velocity = tuple(command_values)
        self.command_active = True

    def stop(self):
        self.active_velocity = (0.0,) * 6
        self.command_active = False
