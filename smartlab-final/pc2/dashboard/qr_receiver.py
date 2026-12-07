"""QR JSON and optional real process-event topic to SQLite. No robot control."""
import argparse
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from specimen_photo import PHOTO_TOPIC, MAX_JSON, save_recognition
from integration_store import save_patient_scan, DEFAULT_DB, initialize, save_scan, save_result, save_event, QR_TOPIC, RESULT_TOPIC

class Receiver(Node):
    def __init__(self, db, qr_topic, event_topic, result_topic=RESULT_TOPIC):
        super().__init__('smart_lab_data_receiver')
        self.db = db
        self.create_subscription(String, PHOTO_TOPIC, self.on_photo, 1)
        self.get_logger().info(f"Vision snapshot topic: {PHOTO_TOPIC}")
        self.create_subscription(String,"/smart_lab/specimen/scanned",self.on_patient,50)
        self.create_subscription(String,qr_topic,self.on_qr,10)
        self.create_subscription(String,event_topic,self.on_event,10)
        self.create_subscription(String,result_topic,self.on_result,10)
    def on_photo(self,msg):
        try:
            if len(msg.data) > MAX_JSON: raise ValueError('Snapshot too large')
            payload = json.loads(msg.data)
            if save_recognition(payload,self.db):
                self.get_logger().info(f"Rack {payload['id']}: RED {payload['red_count']}, BLUE {payload['blue_count']}")
        except Exception as exc:
            self.get_logger().warning(f"Vision snapshot rejected: {exc}")
    def on_patient(self,msg):
        try: save_patient_scan(json.loads(msg.data),self.db)
        except Exception as exc: self.get_logger().warning(f"Specimen rejected: {exc}")
    def on_qr(self,msg):
        try:
            if save_scan(json.loads(msg.data), self.db): self.get_logger().info('QR record saved')
        except Exception as exc:
            self.get_logger().warning(f'QR rejected: {exc}')
    def on_result(self,msg):
        try:
            if save_result(json.loads(msg.data), self.db): self.get_logger().info('Exam result updated')
        except Exception as exc:
            self.get_logger().warning(f'Result rejected: {exc}')
    def on_event(self,msg):
        try: save_event(json.loads(msg.data),self.db)
        except Exception as exc: self.get_logger().warning(f'Event rejected: {type(exc).__name__}')

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--database',type=Path,default=DEFAULT_DB)
    parser.add_argument('--qr-topic',default=QR_TOPIC)
    parser.add_argument('--event-topic',default='/smart_lab/events')
    parser.add_argument('--result-topic',default=RESULT_TOPIC)
    args=parser.parse_args()
    initialize(args.database)
    rclpy.init(); node=Receiver(args.database,args.qr_topic,args.event_topic,args.result_topic)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.try_shutdown()
if __name__=='__main__': main()
