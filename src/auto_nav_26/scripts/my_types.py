class LatLon:
    def __init__(self, latitude=0.0, longitude=0.0):
        self.latitude = latitude
        self.longitude = longitude

class Mission:
    def __init__(self, mission_id=0, task_name=""):
        self.mission_id = mission_id
        self.task_name = task_name