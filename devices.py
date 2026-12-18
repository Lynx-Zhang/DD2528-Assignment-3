"""Common WMS device interface and single-plug charging station."""

from abc import ABC, abstractmethod


class ManagedElement(ABC):
    @abstractmethod
    def getStatus(self) -> dict:
        """Return a snapshot for the WMS monitor."""

    @abstractmethod
    def handle(self, request: dict) -> bool:
        """Acknowledge an accepted command."""


class ChargingStation(ManagedElement):
    def __init__(self, position):
        self.position = position
        self.robot_id = None
        self.status = "FREE"

    def getStatus(self):
        return {"position": self.position, "robot_id": self.robot_id, "status": self.status}

    def handle(self, request):
        robot_id = request["robot_id"]
        action = request["type"]
        if action == "RESERVE" and self.status == "FREE":
            self.robot_id = robot_id
            self.status = "RESERVED"
        elif robot_id != self.robot_id:
            return False
        elif action == "DOCK" and self.status == "RESERVED":
            self.status = "OCCUPIED"
        elif action == "RELEASE":
            self.robot_id = None
            self.status = "FREE"
        else:
            return False
        return True
