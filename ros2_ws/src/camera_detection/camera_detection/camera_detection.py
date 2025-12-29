import time
from os import path
import json

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from sensor_msgs.msg import Image, CompressedImage

from ultralytics import YOLO
from cv_bridge import CvBridge
from picamera2 import Picamera2

from detection_interfaces.action import CameraDetection
from detection_interfaces.msg import CameraDetectionBox, CameraDetectionBoxes
from std_srvs.srv import SetBool

MODEL = "model_v4n_ncnn_model"

cv_bridge = CvBridge()

class CaptureImage(Node):

    def __init__(self):
        super().__init__('capture_image')

        self.__picam2 = None
        # initialize Picamera2, will throw IndexError if no camera found
        self.__picam2 = Picamera2()
        picam2_config = self.__picam2.create_still_configuration({"size": (1640, 1232), "format": "RGB888"})
        self.__picam2.align_configuration(picam2_config)
        self.__picam2.configure(picam2_config)
        self.__picam2.controls.AeEnable = True
        self.__picam2.controls.AwbEnable = True
        self.__picam2.controls.AeConstraintMode = 0
        self.__picam2.controls.Saturation = 1.5
        self.__picam2.start()

        self.get_logger().info("CaptureImage initiated")

    def __del__(self):
        if self.__picam2:
            self.get_logger().info("Stopping Picamera2...")
            self.__picam2.stop()

    def capture_image(self):
        self.get_logger().debug("Capturing frame...")
        frame = self.__picam2.capture_array()
        # frame = frame[:, :, ::-1]
        return frame
    
class PublishImage(Node):
    timer = None
    def __init__(self, capture_image: CaptureImage):
        super().__init__('publish_image')

        self.capture_image = capture_image

        # set QoS profile, reliability to best effort
        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1
        )
        # publish annotated image
        self.det_image_pub = self.create_publisher(CompressedImage, '/detection/image/compressed', qos_profile)
        # publish raw image
        self.raw_image_pub = self.create_publisher(CompressedImage, '/image_raw/compressed', qos_profile)
        self.raw_image_pub_control_srv = self.create_service(SetBool, '/image_raw_pub/control', self.raw_image_pub_control_callback)

        self.timer = self.create_timer(1, self.publish_raw_image)
        self.timer.cancel()
        self.get_logger().info("PublishImage initiated")

    def publish_detected_image(self, img):
        '''Publish the detected image.'''
        self.get_logger().debug("Publishing detected image...")
        msg = cv_bridge.cv2_to_compressed_imgmsg(img)
        self.det_image_pub.publish(msg)

    def publish_raw_image(self):
        '''Publish the raw image.'''
        self.get_logger().debug("Publishing raw image...")
        frame = self.capture_image.capture_image()
        msg = cv_bridge.cv2_to_compressed_imgmsg(frame)
        self.raw_image_pub.publish(msg)

    def raw_image_pub_control_callback(self, request, response):
        '''Callback for the raw image publisher control service.'''

        if self.capture_image is None:
            self.get_logger().warn("CaptureImage not initialized, cannot publish raw image.")
            response.success = False
            return response

        if request.data == True:
            self.timer.reset()
            self.get_logger().info("Resumed publishing raw image.")
        else:
            self.timer.cancel()
            self.get_logger().info("Paused publishing raw image.")
        response.success = True
        return response

class ObjectDetector(Node):
    def __init__(self, capture_image: CaptureImage=None, publish_image: PublishImage=None):
        super().__init__('camera_detection_action_server')
        self.capture_image = capture_image
        self.publish_image = publish_image

        path_to_model = path.join(get_package_share_directory('camera_detection'), MODEL)

        self.detection_model = YOLO(path_to_model, task='detect')

        self.action_server = ActionServer(
            self,
            CameraDetection,
            'camera_detection',
            self.det_get_boxes_callback,
            goal_callback=self.goal_callback

        )
        if capture_image is None:
            self.image_subscriber = ImageSubscriber()

        self.get_logger().info("CameraDetection initiated")
        # time.sleep(20)
        # self.detect(with_test_img=True)

    def goal_callback(self, goal_request):
        """Accept all goals."""
        self.get_logger().info("Received action goal request, accepting..." + str(goal_request))
        return rclpy.action.GoalResponse.ACCEPT
    
    def det_get_boxes_callback(self, goal_handle: ServerGoalHandle):
        '''Callback for the action server.'''
        self.get_logger().info("Received action goal, detecting objects...")
        result = CameraDetection.Result()
        camera_detection_boxes = CameraDetectionBoxes()
        try:
            for i in range(2):
                camera_detection_boxes = self.convert_to_detection_boxes(self.detect(with_test_img=goal_handle.request.with_test_img))
                if camera_detection_boxes.num_boxes == 0:
                    self.get_logger().info("No objects detected. Trying again...")
                    time.sleep(1)
                else:
                    break
        except RuntimeError as e:
            self.get_logger().error("Error during detection: {}".format(e))
            goal_handle.abort()
            result = CameraDetection.Result()
            result.error_message = str(e)
            return result
        if camera_detection_boxes.num_boxes == 0:
            result.error_message = "No objects detected after multiple attempts."
            goal_handle.abort()
        else:
            log_msg = f"Detected {camera_detection_boxes.num_boxes} objects:"
            for box in camera_detection_boxes.boxes:
                log_msg += f"\n     {box.name} ({box.confidence:.2f}%) at ({box.x_position:.0f}, {box.y_position:.0f});"
            self.get_logger().info("Detection succeeded: " + log_msg)
            result.boxes = camera_detection_boxes
            goal_handle.succeed()
        return result


    def detect(self, with_test_img=False) -> str:
        '''Detect objects in an image.
        
        Args:
            with_publisher: Whether to publish the annotated image.
            
        Returns:
            The detection result in JSON format. (empty string if error)
        '''
        if with_test_img:
            self.get_logger().info("Using test image for detection.")
            frame = path.join(get_package_share_directory('camera_detection'), 'image2.png')
        else:
            if self.capture_image:
                frame = self.capture_image.capture_image()
            else:
                self.get_logger().info("Waiting for image from ImageSubscriber...")
                rclpy.spin_once(self.image_subscriber, timeout_sec=5)
                # check if we received an image
                if self.image_subscriber.frame is None:
                    raise RuntimeError("No image received from ImageSubscriber within the timeout period.")
                frame = self.image_subscriber.frame
        
        self.get_logger().info("Running prediction...")
        det_result = self.detection_model.predict(frame, agnostic_nms=True)

        try:
            for result in det_result:
                if self.publish_image:
                    # get the annotated image
                    annotated_img = result.plot(show=False)
                    # get and save the annotated image
                    # file_location = "/home/" + environ['USER'] +"/TurtleBot/image.jpg"
                    # annotated_img = result.plot(show=False, save=True, filename=file_location)

                    # publish the detected image
                    self.publish_image.publish_detected_image(annotated_img)

                det_results_json = result.to_json()
                self.get_logger().debug(det_results_json)

                return det_results_json
        except Exception as e:
            self.get_logger().error(e)
            return ""


    def convert_to_detection_boxes(self, det_result_json: str) -> CameraDetectionBoxes:
        '''Convert the detection result in JSON format to CameraDetectionBoxes.
        
        Args:
            det_result_json: The detection result in JSON format.
            
        Returns:
            The detection result in CameraDetectionBoxes format.
        '''
        
        json_dict = json.loads(det_result_json)
        detection_boxes = CameraDetectionBoxes()
        detection_boxes.num_boxes = 0
        for detection in json_dict:
            detection_box = CameraDetectionBox()
            detection_box.name = detection['name']
            detection_box.confidence = detection['confidence']
            box = detection['box']
            detection_box.x_position = (box['x1'] + box['x2']) / 2
            detection_box.y_position = (box['y1'] + box['y2']) / 2
            detection_boxes.boxes.append(detection_box)
            detection_boxes.num_boxes += 1

        return detection_boxes


class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        
        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.subscription = self.create_subscription(
            CompressedImage,
            '/image_raw/compressed',
            self.subscriber_callback,
            qos_profile)
        self.subscription  # prevent unused variable warning

        self.frame = None

        self.get_logger().info("ImageSubscriber initiated")

    def subscriber_callback(self, msg):
        '''Callback for the subscriber.'''
        self.frame = cv_bridge.compressed_imgmsg_to_cv2(msg)
        self.get_logger().info("Received image.")

def main():
    print('Hi from CameraDetection.')
    rclpy.init()

    try:
        capture_image = CaptureImage()
    except IndexError:
        capture_image = None
        print("No camera found. Using subscriber for images.")
    
    publish_image = None
    publish_image = PublishImage(capture_image)
    object_detector = ObjectDetector(capture_image, publish_image)

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(object_detector)
    if publish_image:
        executor.add_node(publish_image)
    try:
        executor.spin()
    except KeyboardInterrupt:
        print("Shutting down due to KeyboardInterrupt")
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
