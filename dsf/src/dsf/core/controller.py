import time
from dsf.core.commands import CmdStop, Pose2D


class CoreController:
    def __init__(self, adapter):
        self.adapter = adapter
        self.last_command_time = time.time()
        self.mode = "MANUAL"  # MANUAL | AUTO | SAFE_STOP

    def send(self, command):
        self.last_command_time = time.time()
        self.adapter.send(command)

    def tick(self): #TODO: implement periodic safety trigger to the controller, if no commands are received by the controller within 1 second --> The controller switches to SAFE_STOP mode and sends a CmdStop to the rover
        # Watchdog / Safety
        if time.time() - self.last_command_time > 1.0:
            self.mode = "SAFE_STOP"
            self.adapter.send(CmdStop())