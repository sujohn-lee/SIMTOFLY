import argparse
import json
from pathlib import Path
import cv2
from .io.npy_loader import load_temperature_npy
from .pipeline import ThermalDiagnosisPipeline
from .processing.visualizer import render_thermal
from .reporting.report_writer import write_report

def main():
    parser=argparse.ArgumentParser(description="SIMTOFLY thermal diagnosis for a Celsius NPY matrix")
    parser.add_argument("--input",required=True,help="Path to temperature_frame.npy")
    parser.add_argument("--output",default="output/thermal_diagnosis")
    parser.add_argument("--hotspot-threshold",type=float,default=28.0)
    parser.add_argument("--min-area",type=int,default=4)
    parser.add_argument("--warning-delta",type=float,default=5.0)
    parser.add_argument("--critical-delta",type=float,default=10.0)
    args=parser.parse_args()
    frame=load_temperature_npy(args.input)
    pipeline=ThermalDiagnosisPipeline(args.hotspot_threshold,args.min_area,
                                      args.warning_delta,args.critical_delta)
    analysis=pipeline.process(frame)
    output_dir=Path(args.output).expanduser()
    output_dir.mkdir(parents=True,exist_ok=True)
    paths=write_report(analysis,output_dir)
    image=render_thermal(frame.temperature_c,analysis.hotspots)
    image_path=output_dir/"thermal_heatmap.png"
    if not cv2.imwrite(str(image_path),cv2.cvtColor(image,cv2.COLOR_RGB2BGR)):
        raise RuntimeError(f"Could not write heatmap: {image_path}")
    print(json.dumps({
        "statistics":analysis.statistics,"hotspot_count":len(analysis.hotspots),
        "diagnoses":[{"hotspot_id":d.hotspot_id,"severity":d.severity,
                      "delta_temperature_c":d.delta_temperature_c,"message":d.message}
                     for d in analysis.diagnoses],
        "report_files":paths,"heatmap":str(image_path),
    },ensure_ascii=False,indent=2))

if __name__=="__main__":
    main()
