"""Test only: explicit fixture counts, no robot control and no inference."""
import argparse,base64,json,time,uuid
from pathlib import Path
from specimen_photo import PHOTO_TOPIC, validate_photo

def main():
    p=argparse.ArgumentParser();p.add_argument('sample',choices=['1','2'],default='1',nargs='?');a=p.parse_args()
    name,red,blue=('specimen_photo_test.jpg',4,4) if a.sample=='1' else ('specimen_photo_test2.jpg',2,5)
    image=(Path(__file__).parent/'samples'/name).read_bytes();validate_photo(image)
    payload=dict(id='TEST-'+uuid.uuid4().hex,phase='stopped',slots=['RED']*red+['BLUE']*blue+['EMPTY']*(12-red-blue),red_count=red,blue_count=blue,image_b64=base64.b64encode(image).decode())
    import rclpy
    from rclpy.node import Node
    from rclpy.duration import Duration
    from std_msgs.msg import String
    rclpy.init();node=Node('smart_lab_recognition_test')
    try:
        pub=node.create_publisher(String,PHOTO_TOPIC,1)
        end=time.monotonic()+10
        while not pub.get_subscription_count():
            if time.monotonic()>end: raise SystemExit('Start run.sh receiver first; check domain 152')
            rclpy.spin_once(node,timeout_sec=.1)
        pub.publish(String(data=json.dumps(payload)))
        print(f'TEST {payload["id"]}: RED {red}, BLUE {blue}')
        if not pub.wait_for_all_acked(timeout=Duration(seconds=3)):
            raise SystemExit('DDS acknowledgement timeout')
    finally:
        node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
