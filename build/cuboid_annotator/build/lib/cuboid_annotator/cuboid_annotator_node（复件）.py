#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import cv2
import numpy as np
import json
import os
import threading
import sys

class CuboidAnnotatorROS(Node):
    def __init__(self):
        super().__init__('cuboid_annotator_ros')
        
        # 声明参数 - 使用原生类型
        self.declare_parameter('image_path', '')
        self.declare_parameter('camera_matrix', '')  # 作为字符串处理
        self.declare_parameter('dist_coeffs', '')    # 作为字符串处理
        self.declare_parameter('object_width', 0.118)
        self.declare_parameter('object_height', 0.123)
        self.declare_parameter('object_depth', 0.067)
        self.declare_parameter('output_path', 'cuboid_annotations.json')
        
        # 获取参数值
        image_path = self.get_parameter('image_path').value
        camera_matrix_str = self.get_parameter('camera_matrix').value
        dist_coeffs_str = self.get_parameter('dist_coeffs').value
        object_width = self.get_parameter('object_width').value
        object_height = self.get_parameter('object_height').value
        object_depth = self.get_parameter('object_depth').value
        output_path = self.get_parameter('output_path').value
        
        # 解析相机矩阵
        camera_matrix = self.parse_camera_matrix(camera_matrix_str)
        
        # 解析畸变系数
        dist_coeffs = self.parse_dist_coeffs(dist_coeffs_str)
        
        # 处理图像路径
        if not image_path:
            self.get_logger().error("未提供图像路径参数 'image_path'")
            return
        
        image_path = os.path.expanduser(image_path)
        if not os.path.exists(image_path):
            self.get_logger().error(f"图像文件不存在: {image_path}")
            self.log_possible_paths()
            return
        
        # 处理输出路径
        output_path = os.path.expanduser(output_path)
        os.makedirs(os.path.dirname(output_path), exist_ok=True)
        
        # 创建并启动标注器
        try:
            self.annotator = ManualAnnotator(
                image_path=image_path,
                output_file=output_path,
                object_width=object_width,
                object_height=object_height,
                object_depth=object_depth,
                logger=self.get_logger()
            )
        except Exception as e:
            self.get_logger().error(f"创建标注器失败: {str(e)}")
            return
        
        # 在单独的线程中运行标注界面
        self.annotation_thread = threading.Thread(
            target=self.annotator.run,
            args=(camera_matrix, dist_coeffs)
        )
        self.annotation_thread.daemon = True
        self.annotation_thread.start()
        
        # 创建定时器检查线程状态
        self.timer = self.create_timer(0.5, self.check_thread_status)
        
        self.get_logger().info(f"图像路径: {image_path}")
        self.get_logger().info(f"相机矩阵:\n{camera_matrix}")
        self.get_logger().info(f"畸变系数: {dist_coeffs}")
        self.get_logger().info(f"长方体尺寸: W:{object_width:.3f}m H:{object_height:.3f}m D:{object_depth:.3f}m")
        self.get_logger().info(f"输出文件: {output_path}")
        self.get_logger().info("长方体标注节点已启动")
    
    def parse_camera_matrix(self, matrix_str):
        """安全解析相机矩阵"""
        default_matrix = np.array([
            [1000.0, 0.0, 640.0],
            [0.0, 1000.0, 360.0],
            [0.0, 0.0, 1.0]
        ], dtype=np.float32)
        
        if not matrix_str:
            self.get_logger().warn("未提供相机矩阵，使用默认值")
            return default_matrix
        
        try:
            # 去除可能的空格
            clean_str = matrix_str.replace(" ", "")
            
            # 按逗号分割
            elements = clean_str.split(',')
            if len(elements) != 9:
                self.get_logger().error(f"相机矩阵需要9个元素，但提供了 {len(elements)} 个")
                return default_matrix
            
            # 转换为浮点数并重塑为3x3矩阵
            values = [float(x) for x in elements]
            camera_matrix = np.array(values, dtype=np.float32).reshape(3, 3)
            
            return camera_matrix
        except Exception as e:
            self.get_logger().error(f"解析相机矩阵失败: {str(e)}")
            return default_matrix
    
    def parse_dist_coeffs(self, coeffs_str):
        """安全解析畸变系数"""
        default_coeffs = np.zeros(5, dtype=np.float32)
        
        if not coeffs_str:
            self.get_logger().warn("未提供畸变系数，使用默认值 (全零)")
            return default_coeffs
        
        try:
            # 去除可能的空格
            clean_str = coeffs_str.replace(" ", "")
            
            # 按逗号分割
            elements = clean_str.split(',')
            num_elements = len(elements)
            
            # 确保有4-5个元素
            if num_elements < 4:
                self.get_logger().warn(f"期望至少4个畸变系数，但提供了 {num_elements} 个，不足的设置为0")
                
            # 取最多5个元素
            values = [float(x) for x in elements[:5]]
            
            # 填充到5个元素
            while len(values) < 5:
                values.append(0.0)
            
            return np.array(values, dtype=np.float32)
        except Exception as e:
            self.get_logger().error(f"解析畸变系数失败: {str(e)}")
            return default_coeffs
    
    def log_possible_paths(self):
        """记录可能的图像文件位置"""
        self.get_logger().info("在以下位置尝试查找图像文件:")
        possible_paths = [
            "/home/rarebot/ros2_ws/src/cuboid_annotator/pictures/pic.jpg",
            os.path.join(os.getcwd(), "pic.jpg"),
            os.path.expanduser("~/pic.jpg"),
            "/tmp/pic.jpg"
        ]
        
        for path in possible_paths:
            exists = os.path.exists(path)
            self.get_logger().info(f" - {path}: {'存在' if exists else '不存在'}")
    
    def check_thread_status(self):
        if not self.annotation_thread.is_alive():
            self.get_logger().info("标注线程已完成，关闭节点")
            self.destroy_node()
            rclpy.shutdown()

class ManualAnnotator:
    def __init__(self, image_path, output_file="annotations.json", 
                 object_width=0.118, object_height=0.123, object_depth=0.067, 
                 logger=None):
        # 保存日志记录器对象
        self.logger = logger
        
        try:
            self.image = cv2.imread(image_path)
            if self.image is None:
                raise FileNotFoundError(f"无法加载图像: {image_path}")
        except Exception as e:
            # 使用正确的日志记录方法
            self.logger.error(f"错误: {str(e)}")
            raise
        
        self.points = []
        self.window_name = "Annotate Cuboid Corners"
        self.output_file = os.path.expanduser(output_file)
        
        # 使用正确的日志记录方法
        if self.logger:
            self.logger.info(f"成功加载图像: {image_path} (尺寸: {self.image.shape[1]}x{self.image.shape[0]})")
        else:
            print(f"成功加载图像: {image_path} (尺寸: {self.image.shape[1]}x{self.image.shape[0]})")

        # 对象尺寸（米）
        self.object_width = object_width
        self.object_height = object_height
        self.object_depth = object_depth
        
        if self.logger:
            self.logger.info(f"物体尺寸: 宽={object_width:.3f}m, 高={object_height:.3f}m, 深={object_depth:.3f}m")
        else:
            print(f"物体尺寸: 宽={object_width:.3f}m, 高={object_height:.3f}m, 深={object_depth:.3f}m")

        # 将单位从米转换为毫米
        self.object_width_mm = self.object_width * 1000
        self.object_height_mm = self.object_height * 1000
        self.object_depth_mm = self.object_depth * 1000

        # 3D坐标（单位：毫米）
        self.obj_points_3d = np.array([
            # 底面四个点 (Z=0)
            [-self.object_width_mm / 2, -self.object_height_mm / 2, 0],
            [self.object_width_mm / 2, -self.object_height_mm / 2, 0],
            [self.object_width_mm / 2, self.object_height_mm / 2, 0],
            [-self.object_width_mm / 2, self.object_height_mm / 2, 0],
            # 顶面四个点 (Z=object_depth)
            [-self.object_width_mm / 2, -self.object_height_mm / 2, self.object_depth_mm],
            [self.object_width_mm / 2, -self.object_height_mm / 2, self.object_depth_mm],
            [self.object_width_mm / 2, self.object_height_mm / 2, self.object_depth_mm],
            [-self.object_width_mm / 2, self.object_height_mm / 2, self.object_depth_mm]
        ], dtype=np.float32)
        
        if self.logger:
            self.logger.info("3D坐标点已初始化:")
            for i, point in enumerate(self.obj_points_3d):
                self.logger.info(f" 点{i+1}: ({point[0]:.1f}, {point[1]:.1f}, {point[2]:.1f}) mm")
        else:
            print("3D坐标点已初始化:")
            for i, point in enumerate(self.obj_points_3d):
                print(f" 点{i+1}: ({point[0]:.1f}, {point[1]:.1f}, {point[2]:.1f}) mm")

    def mouse_callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            if len(self.points) < 7:
                self.points.append((x, y))
                if self.logger:
                    self.logger.info(f"标注点 {len(self.points)}: ({x}, {y})")
                else:
                    print(f"标注点 {len(self.points)}: ({x}, {y})")
                self.draw_annotations()

        elif event == cv2.EVENT_RBUTTONDOWN:
            if len(self.points) > 0:
                removed = self.points.pop()
                if self.logger:
                    self.logger.info(f"撤销上一个标注点: ({removed[0]}, {removed[1]})")
                else:
                    print(f"撤销上一个标注点: ({removed[0]}, {removed[1]})")
                self.draw_annotations()

    def draw_annotations(self):
        img = self.image.copy()

        # 绘制已标注的点
        for i, (x, y) in enumerate(self.points):
            color = (0, 0, 255) if i < 4 else (255, 0, 0)  # 顶面红色，底面蓝色
            cv2.circle(img, (x, y), 5, color, -1)
            cv2.putText(img, str(i + 1), (x + 10, y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

        # 绘制顶面四边形
        if len(self.points) >= 4:
            for i in range(4):
                cv2.line(img, self.points[i], self.points[(i + 1) % 4], (0, 255, 0), 2)

        cv2.imshow(self.window_name, img)

    def calculate_ground_points(self, camera_matrix, dist_coeffs):
        if len(self.points) < 7:
            if self.logger:
                self.logger.error("错误：需要标注7个点（4个顶面 + 3个底面）！")
            else:
                print("错误：需要标注7个点（4个顶面 + 3个底面）！")
            return None

        img_points_top = np.array(self.points[:4], dtype=np.float32).reshape(-1, 2)
        img_points_bottom_visible = np.array(self.points[4:7], dtype=np.float32).reshape(-1, 2)

        obj_points_top = self.obj_points_3d[4:8]
        obj_points_bottom_visible = self.obj_points_3d[[0, 1, 2]]

        obj_points = np.vstack((obj_points_top, obj_points_bottom_visible))
        img_points = np.vstack((img_points_top, img_points_bottom_visible))

        success, rvec, tvec = cv2.solvePnP(
            obj_points,
            img_points,
            camera_matrix,
            dist_coeffs,
            flags=cv2.SOLVEPNP_EPNP
        )

        if not success:
            if self.logger:
                self.logger.error("PnP解算失败！请检查标注点是否正确。")
            else:
                print("PnP解算失败！请检查标注点是否正确。")
            return None

        obj_points_bottom = self.obj_points_3d[:4]
        img_points_bottom, _ = cv2.projectPoints(
            obj_points_bottom,
            rvec,
            tvec,
            camera_matrix,
            dist_coeffs
        )

        img_points_bottom = img_points_bottom.reshape(-1, 2)
        return img_points_bottom, rvec, tvec

    def save_annotations(self, camera_matrix, dist_coeffs):
        if len(self.points) != 7:
            if self.logger:
                self.logger.error("错误：需要标注7个点（4个顶面 + 3个底面）！")
            else:
                print("错误：需要标注7个点（4个顶面 + 3个底面）！")
            return False

        result = self.calculate_ground_points(camera_matrix, dist_coeffs)
        if result is None:
            return False

        img_points_bottom, rvec, tvec = result
        img_points = np.vstack((img_points_bottom, np.array(self.points[:4], dtype=np.float32)))
        
        rotation_matrix, _ = cv2.Rodrigues(rvec)
        obj_points_transformed = np.dot(rotation_matrix, self.obj_points_3d.T).T + tvec.T

        data = {
            "image_points": img_points.tolist(),
            "object_points": obj_points_transformed.tolist(),
            "object_dimensions": {
                "width": self.object_width_mm,
                "height": self.object_height_mm,
                "depth": self.object_depth_mm
            },
            "rotation_vector": rvec.tolist(),
            "translation_vector": tvec.tolist()
        }

        with open(self.output_file, 'w') as f:
            json.dump(data, f, indent=4)
        
        if self.logger:
            self.logger.info(f"标注结果已保存至 {self.output_file}")
            self.logger.info("3D坐标（单位：毫米，基于摄像头坐标系）：")
            for i, point in enumerate(obj_points_transformed):
                distance = np.sqrt(point[0]**2 + point[1]**2 + point[2]**2)
                self.logger.info(f"角点 {i + 1}: ({point[0]:.1f}, {point[1]:.1f}, {point[2]:.1f}) - 距离: {distance:.1f} mm")
            
            # 输出旋转向量和平移向量
            self.logger.info("旋转向量 (rvec): " + str(rvec.flatten()))
            self.logger.info("平移向量 (tvec, 单位：毫米): " + str(tvec.flatten() * 1000))
        else:
            print(f"标注结果已保存至 {self.output_file}")
            print("3D坐标（单位：毫米，基于摄像头坐标系）：")
            for i, point in enumerate(obj_points_transformed):
                distance = np.sqrt(point[0]**2 + point[1]**2 + point[2]**2)
                print(f"角点 {i + 1}: ({point[0]:.1f}, {point[1]:.1f}, {point[2]:.1f}) - 距离: {distance:.1f} mm")
            
            print("旋转向量 (rvec): " + str(rvec.flatten()))
            print("平移向量 (tvec, 单位：毫米): " + str(tvec.flatten() * 1000))

        self.visualize_and_save(img_points, rvec, tvec)
        return True

    def visualize_and_save(self, img_points, rvec, tvec):
        rotation_matrix, _ = cv2.Rodrigues(rvec)
        obj_points_transformed = np.dot(rotation_matrix, self.obj_points_3d.T).T + tvec.T

        img = self.image.copy()

        for i, (x, y) in enumerate(img_points):
            color = (0, 0, 255) if i < 4 else (255, 0, 0)
            cv2.circle(img, (int(x), int(y)), 6, color, -1)
            cv2.putText(img, f"{i + 1}", (int(x) + 10, int(y) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            
            x_3d, y_3d, z_3d = obj_points_transformed[i]
            
            # 只标注关键点的3D坐标
            if i in [0, 3, 4, 7]:
                cv2.putText(img, f"({x_3d:.1f},{y_3d:.1f},{z_3d:.1f})",
                            (int(x) + 20, int(y) + 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)

        # 保存可视化图像
        output_image_path = os.path.splitext(self.output_file)[0] + "_visualized.jpg"
        cv2.imwrite(output_image_path, img)
        if self.logger:
            self.logger.info(f"可视化图像已保存至 {output_image_path}")
        else:
            print(f"可视化图像已保存至 {output_image_path}")
        
        # 显示可视化图像（3秒）
        cv2.imshow("Annotation Results", img)
        cv2.waitKey(3000)
        cv2.destroyWindow("Annotation Results")

    def run(self, camera_matrix, dist_coeffs):
        cv2.namedWindow(self.window_name)
        cv2.setMouseCallback(self.window_name, self.mouse_callback)
        self.draw_annotations()

        if self.logger:
            self.logger.info("===== 操作指南 =====")
            self.logger.info("- 左键点击标注7个点：")
            self.logger.info("  1-4: 顶面四角（顺时针或逆时针顺序标注）")
            self.logger.info("  5-7: 底面三个可见角点（按顺序标注点1、2、3）")
            self.logger.info("- 右键点击撤销上一个点")
            self.logger.info("- 按 's' 保存标注结果")
            self.logger.info("- 按 'q' 退出（不保存）")
            self.logger.info("===================")
        else:
            print("===== 操作指南 =====")
            print("- 左权点击标注7个点：")
            print("  1-4: 顶面四角（顺时针或逆时针顺序标注）")
            print("  5-7: 底面三个可见角点（按顺序标注点1、2、3）")
            print("- 右键点击撤销上一个点")
            print("- 按 's' 保存标注结果")
            print("- 按 'q' 退出（不保存）")
            print("===================")

        while True:
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                if self.logger:
                    self.logger.info("退出标注，不保存结果")
                else:
                    print("退出标注，不保存结果")
                break
            elif key == ord('s'):
                if self.save_annotations(camera_matrix, dist_coeffs):
                    break

        cv2.destroyAllWindows()
        return True

def main(args=None):
    rclpy.init(args=args)
    try:
        node = CuboidAnnotatorROS()
        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()
    except Exception as e:
        print(f"节点运行时发生错误: {str(e)}")
        sys.exit(1)

if __name__ == '__main__':
    main()
