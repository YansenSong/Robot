from collections import Counter, defaultdict


class Summary:
    def __init__(self):
        self.count = Counter()
        self.ids = defaultdict(set)
        self.maxima = {}
        self.loss = Counter()
        self.boot_samples = {}

    def add(self, group, row):
        event, data = row["event"], row["data"]
        self.count[event] += 1
        self.ids["boots"].add(row["boot_id"])
        self.ids["writers"].add(row["writer_id"])
        if event in ("resource_snapshot", "service_started") and "uptime_seconds" in data:
            end = row["timestamp"] / 1000
            start = end - data["uptime_seconds"]
            self.boot_samples[row["boot_id"]] = (start, end)
        if row.get("late"):
            self.loss["late_records"] += 1
        if data.get("truncated"):
            self.loss["truncated"] += 1
        if event == "data_loss":
            self.loss.update(data)
        if event == "tail_recovered":
            self.loss["lost_bytes"] += data["lost_bytes"]
        if event == "resource_snapshot":
            for name in ("cpu_percent", "memory_percent", "temperature_c"):
                if data.get(name) is not None:
                    self.maxima[name] = max(self.maxima.get(name, data[name]), data[name])
        if group == "mission":
            run = row.get("run_id")
            if event in ("task_started", "task_queued") and run:
                self.ids["received"].add(run)
            if event in ("task_finished", "task_cancelled", "task_terminated", "task_failed") and run:
                self.ids[event].add(run)
        if group == "inspection" and event in ("risk_alarm", "risk_closed", "perception_result"):
            self.ids[event].add(row.get("event_id") if event != "perception_result" else data.get("result_id"))
        if group == "alarm" and event in ("fault_raised", "device_alarm", "risk_alarm",
                                          "storage_pressure", "software_stop_raised"):
            key = row.get("event_id", row["seq"])
            if key not in self.ids["alerts"]:
                self.ids["alerts"].add(key)
                self.count[row["level"]] += 1

    def result(self, midnight):
        n = {k: len(v) for k, v in self.ids.items()}
        c = self.count
        observed = sum(max(0, end - max(start, midnight)) for start, end in self.boot_samples.values())
        return {
            "system": {"boot_count": n.get("boots", 0), "uptime_seconds": None,
                       "observed_uptime_seconds": int(observed) if self.boot_samples else None,
                       "node_restart_count": max(0, n.get("writers", 0) - n.get("boots", 0)),
                       **{"max_" + k: self.maxima.get(k) for k in
                          ("cpu_percent", "memory_percent", "temperature_c")}},
            "mission": {"received": n.get("received", 0), "completed": n.get("task_finished", 0),
                        "failed": n.get("task_failed", 0), "rejected": c["task_rejected"],
                        "cancelled": n.get("task_cancelled", 0) + n.get("task_terminated", 0),
                        "preemptions": c["task_preempted"],
                        "schedules": {key: c["schedule_" + key] for key in
                                      ("started", "skipped", "rejected", "unknown")}},
            "alarm": {"warnings": c["WARN"], "errors": c["ERROR"], "fatal": c["FATAL"],
                      "software_stops": c["software_stop_raised"], "emergency_stops": None},
            "config": {"changes": c["config_changed"] + c["risk_config_result"],
                       "map_activations": c["map_activated"]},
            "inspection": {"perception_results": n.get("perception_result", 0),
                           "risks_opened": n.get("risk_alarm", 0), "risks_closed": n.get("risk_closed", 0)},
            "quality": {"partial": True, "unknown": ["uptime_seconds", "emergency_stops"],
                        "invalid_records": 0, "late_records": 0, **self.loss},
        }
