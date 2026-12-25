import csv
import json
from dataclasses import asdict
from pathlib import Path

def write_report(analysis, output_dir):
    output = Path(output_dir).expanduser()
    output.mkdir(parents=True,exist_ok=True)
    payload = {
        "frame_id":analysis.frame.frame_id,"source":analysis.frame.source,
        "timestamp":analysis.frame.timestamp,"unit":"degC",
        "statistics":analysis.statistics,
        "hotspots":[asdict(x) for x in analysis.hotspots],
        "diagnoses":[asdict(x) for x in analysis.diagnoses],
        "note":"Thresholds are development settings, not certified safety limits.",
    }
    json_path = output/"thermal_diagnosis_report.json"
    with json_path.open("w",encoding="utf-8") as stream:
        json.dump(payload,stream,ensure_ascii=False,indent=2)
    csv_path = output/"thermal_diagnosis_report.csv"
    fields=["hotspot_id","severity","status","max_temperature_c",
            "background_temperature_c","delta_temperature_c","message"]
    with csv_path.open("w",encoding="utf-8",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=fields); writer.writeheader()
        for x in analysis.diagnoses:
            writer.writerow({key:getattr(x,key) for key in fields})
    return {"json":str(json_path),"csv":str(csv_path)}
