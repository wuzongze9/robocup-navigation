"""Finite multi-object search with immutable, time-stamped findings."""
import copy
import math
import threading
import uuid

LABELS = {"scissors":"剪刀","orange":"橙子","apple":"苹果","banana":"香蕉",
          "cup":"杯子","book":"书本","keyboard":"键盘","mouse":"鼠标"}


class SearchSession:
    def __init__(self):
        self.lock = threading.RLock()
        self.state = "idle"
        self.run_id = None
        self.map_id = self.epoch = None
        self.targets = {}
        self.findings = []
        self.tracks = []
        self.rooms = []
        self.reason = ""
        self.pending = None

    def snapshot(self):
        with self.lock:
            counts = {label:sum(x["label"]==label for x in self.findings) for label in self.targets}
            return copy.deepcopy({"state":self.state,"run_id":self.run_id,"map_id":self.map_id,
                "targets":[{"label":k,"name":LABELS[k],"required":v,"found":counts[k]} for k,v in self.targets.items()],
                "findings":self.findings,"phase":"observing" if self.pending else "navigating",
                "reason":self.reason,"started_ns":getattr(self,"start_ns",None)})

    def active(self):
        with self.lock:
            return self.state in ("running","paused")

    def start(self, map_id, epoch, targets, rooms, now_ns):
        from .semantic import validate_rooms
        if not isinstance(targets,dict) or not targets or len(targets)>len(LABELS):
            raise ValueError("请选择寻物目标")
        if any(k not in LABELS or type(v) is not int or not 1<=v<=10 for k,v in targets.items()):
            raise ValueError("目标类别或数量无效")
        rooms = validate_rooms(rooms)
        if not rooms:
            raise ValueError("请先标注房间范围")
        with self.lock:
            if self.active():
                raise ValueError("请先结束当前寻物")
            self.run_id = uuid.uuid4().hex
            self.map_id, self.epoch = map_id, epoch
            self.targets = dict(targets)
            self.rooms = rooms
            self.start_ns = now_ns
            self.findings, self.tracks = [], []
            self.pending = None
            self.state, self.reason = "running", ""

    def observe(self, callback, goal, now_ns):
        with self.lock:
            if self.state != "running":
                return False
            # Six seconds of image capture plus four seconds of inference drain.
            seconds=max(2.,min(12.,float(goal.get("capture_seconds",6.))))
            through=now_ns+600_000_000+int(seconds*1e9)
            self.pending = {"callback":callback,"from_ns":now_ns+600_000_000,
                            "through_ns":through,"until_ns":through+4_000_000_000,
                            "last_processed_ns":0,"goal":copy.deepcopy(goal)}
            return True

    def cancel_observation(self):
        with self.lock:
            pending, self.pending = self.pending, None
        if pending:
            pending["callback"]("CANCELED", {"reason":"search_observation_canceled"})
            return True
        return False

    def stop(self, state="stopped", reason=""):
        with self.lock:
            self.state, self.reason = state, reason
            self.pending = None

    def ingest(self, batch, now_ns):
        """Return new findings; delayed inference retains its original room."""
        from .semantic import room_at
        with self.lock:
            if self.state!="running" or self.pending is None:
                return []
            if (batch.get("map_id")!=self.map_id or batch.get("epoch")!=self.epoch
                    or batch.get("run_id")!=self.run_id):
                return []
            stamp = batch.get("stamp_ns")
            if type(stamp) is not int or not 0<=now_ns-stamp<=4_000_000_000:
                return []
            self.pending["last_processed_ns"]=max(stamp,self.pending["last_processed_ns"])
            if not self.pending["from_ns"]<=stamp<=self.pending["through_ns"]:
                return []
            new = []
            used = set()
            for detection in batch.get("detections",[]):
                label, point = detection.get("label"), detection.get("position")
                score = detection.get("score")
                if label not in self.targets or not isinstance(point,dict) or type(score) not in (float,int) or not math.isfinite(score) or not .6<=score<=1.:
                    continue
                try:
                    x,y,u = float(point["x"]),float(point["y"]),float(point["uncertainty"])
                    if not all(math.isfinite(v) for v in (x,y,u)) or not 0<=u<=.15:
                        continue
                except (TypeError,ValueError,KeyError):
                    continue
                room = room_at(self.rooms,(x,y),max(.12,u))
                if room is None:
                    continue
                nearest = None
                distance = .18
                for track in self.tracks:
                    if track["label"]!=label or track["id"] in used:
                        continue
                    d=math.hypot(x-track["x"],y-track["y"])
                    if d<distance:
                        distance,nearest=d,track
                if nearest is None:
                    nearest={"id":uuid.uuid4().hex,"label":label,"x":x,"y":y,"room":room,
                             "first_ns":stamp,"last_ns":0,"hits":0,"confirmed":False}
                    if len(self.tracks)>=512:
                        removable=next((t for t in self.tracks if not t["confirmed"]),None)
                        if removable is None:
                            continue
                        self.tracks.remove(removable)
                    self.tracks.append(nearest)
                used.add(nearest["id"])
                if stamp<=nearest["last_ns"]:
                    continue
                if room!=nearest["room"] or stamp-nearest["last_ns"]>3_000_000_000:
                    nearest.update(first_ns=stamp,hits=0,room=room)
                nearest.update(x=x,y=y,last_ns=stamp,hits=nearest["hits"]+1)
                if nearest["confirmed"] or nearest["hits"]<3 or stamp-nearest["first_ns"]<400_000_000:
                    continue
                count=sum(f["label"]==label for f in self.findings)
                if count>=self.targets[label]:
                    continue
                nearest["confirmed"]=True
                finding={"id":nearest["id"],"label":label,"name":LABELS[label],"room":room,
                         "x":x,"y":y,"stamp_ns":stamp,"confirmed_ns":now_ns,"score":float(score),
                         "text":"在%s找到%s"%(room,LABELS[label])}
                self.findings.append(finding)
                new.append(copy.deepcopy(finding))
            return new

    def all_found(self):
        with self.lock:
            return bool(self.targets) and all(sum(x["label"]==k for x in self.findings)>=v for k,v in self.targets.items())

    def tick_observation(self, now_ns):
        with self.lock:
            pending = self.pending
            if self.state!="running" or pending is None:
                return
            drained=now_ns>=pending["through_ns"] and pending["last_processed_ns"]>=pending["through_ns"]
            if not drained and now_ns<pending["until_ns"]:
                return
            self.pending = None
        pending["callback"]("SUCCEEDED", {"search_observed":True})

    def pause(self):
        with self.lock:
            if self.state=="running":
                self.state="paused"

    def resume(self):
        with self.lock:
            if self.state=="paused":
                self.state="running"
