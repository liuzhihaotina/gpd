"""Offline RGB ↔ sequential static-read baseline audit; no live relabeling.

Optional JSON records are caller-supplied, not authenticated telemetry.
This CLI never contacts camera/robot, assigns monotonic times, or issues actions.
"""
import argparse
import json
from pathlib import Path

from arm_visual_servo_external.vision.visual_baseline import audit_visual_baseline


def run(image, output_dir, *, capture_record=None, static_read_record=None):
    root=Path(output_dir)
    root.mkdir(mode=0o700,parents=True,exist_ok=False)
    capture=(json.loads(Path(capture_record).read_text())
             if capture_record is not None else None)
    state=(json.loads(Path(static_read_record).read_text())
           if static_read_record is not None else None)
    result=audit_visual_baseline(image,capture=capture,state=state)
    result['input_source']='local_files_only_untrusted_metadata'
    result['image_path']=str(image)
    result['capture_record_supplied']=capture_record is not None
    result['static_read_record_supplied']=static_read_record is not None
    (root/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--capture-record',type=Path)
    parser.add_argument('--static-read-record',type=Path)
    args=parser.parse_args()
    row=run(args.image,args.output_dir,capture_record=args.capture_record,
            static_read_record=args.static_read_record)
    print(json.dumps(row,ensure_ascii=False,indent=2,allow_nan=False))
