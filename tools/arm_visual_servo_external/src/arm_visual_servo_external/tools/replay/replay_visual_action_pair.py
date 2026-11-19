"""Offline RGB action-pair review from saved files; never creates actions.

Omit records when unavailable. Captures and hardware/action records are parsed
from local JSON but cannot authenticate source truth or authorize any IO.
"""
import argparse
import json
from pathlib import Path

from arm_visual_servo_external.vision.visual_action_pair import audit_action_pair


def run(before_image, output_dir, *, after_image=None, before_capture=None,
        after_capture=None, before_state=None, after_state=None, action=None):
    root=Path(output_dir)
    root.mkdir(mode=0o700,parents=True,exist_ok=False)
    def load(path):
        return json.loads(Path(path).read_text()) if path is not None else None
    result=audit_action_pair(before_image,after_image,
                before_capture=load(before_capture),after_capture=load(after_capture),
                before_state=load(before_state),after_state=load(after_state),
                action=load(action))
    result['input_source']='local_files_only_untrusted_metadata'
    result['before_image_path']=str(before_image)
    result['after_image_supplied']=after_image is not None
    result['motion_record_supplied']=action is not None
    (root/'result.json').write_text(json.dumps(result,ensure_ascii=False,
                                          indent=2,allow_nan=False)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--before-image',required=True,type=Path)
    p.add_argument('--output-dir',required=True,type=Path)
    for option in ('after-image','before-capture','after-capture',
                   'before-state','after-state','action'):
        p.add_argument('--'+option,type=Path)
    args=p.parse_args()
    print(json.dumps(run(args.before_image,args.output_dir,
         after_image=args.after_image,before_capture=args.before_capture,
         after_capture=args.after_capture,before_state=args.before_state,
         after_state=args.after_state,action=args.action),
         ensure_ascii=False,indent=2,allow_nan=False))
