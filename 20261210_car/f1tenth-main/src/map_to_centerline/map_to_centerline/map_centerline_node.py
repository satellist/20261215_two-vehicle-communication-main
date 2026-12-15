#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import cv2
import yaml
import csv
import os
from map_to_centerline import centerline

class MapCenterlineNode(Node):
    def __init__(self):
        super().__init__('map_centerline_node')

        # 1. 宣告 ROS 2 參數，並提供預設值
        self.declare_parameter('yaml_path', '/home/chanky/my_map.yaml')
        self.declare_parameter('png_path', '/home/chanky/my_map.pgm')
        self.declare_parameter('output_csv', '/home/chanky/newf1_ws/src/car_control/car_control/waypoints/waypoints.csv')

        # 2. 獲取參數值
        self.yaml_path = self.get_parameter('yaml_path').get_parameter_value().string_value
        self.png_path = self.get_parameter('png_path').get_parameter_value().string_value
        self.output_csv = self.get_parameter('output_csv').get_parameter_value().string_value

        self.get_logger().info("--- 開始讀地圖計算中心線 ---")
        self.process_map()

    def process_map(self):
        # 檢查檔案是否存在
        if not os.path.exists(self.yaml_path):
            self.get_logger().error(f"找不到 YAML 檔: {self.yaml_path}")
            return
        if not os.path.exists(self.png_path):
            self.get_logger().error(f"找不到圖片檔: {self.png_path}")
            return

        # 1. 讀取 YAML 配置
        with open(self.yaml_path, 'r') as f:
            map_data = yaml.safe_load(f)
        
        res = map_data['resolution']        
        origin_x = map_data['origin'][0]    
        origin_y = map_data['origin'][1]    
        
        img = cv2.imread(self.png_path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            self.get_logger().error(f"無法讀取圖片: {self.png_path}")
            return


        # 2. 中心線 = 到內牆和到外牆等距離的封閉曲線（算法說明見 centerline.py）
        try:
            pts, info = centerline.compute(img, res, origin_x, origin_y)
        except centerline.CenterlineError as e:
            self.get_logger().error(f"無法產生中心線：{e}")
            return
        center_points = [tuple(p) for p in pts]
        self.get_logger().info(
            f"全長 {info['length']:.2f} m，賽道寬 {info['width_min']:.2f}~{info['width_max']:.2f} m，"
            f"離牆最近 {info['clearance_min']:.2f} m，島面積 {info['island_area']:.2f} m²")
        if info['other_islands']:
            self.get_logger().warn(f"賽道裡還有 {info['other_islands']} 個小障礙物 / 雜點，中心線沒有避開它們")
        if info['off_track'] or info['clearance_min'] < 0.15:
            self.get_logger().error(
                f"⚠ 中心線有 {info['off_track']} 點不在可走區、離牆最近 {info['clearance_min']:.2f} m："
                "不要直接拿來自走，先看預覽")

        # 建立輸出目錄（如果不存在的話）
        os.makedirs(os.path.dirname(self.output_csv), exist_ok=True)

        # 6. 儲存為 CSV
        with open(self.output_csv, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['x', 'y'])
            for p in center_points:
                writer.writerow(p)

        self.get_logger().info("中心線處理完成")
        self.get_logger().info(f"生成點數: {len(center_points)} -> 檔案儲存至: {self.output_csv}")

def main(args=None):
    rclpy.init(args=args)
    node = MapCenterlineNode()
    # 由於此任務是一次性的（生完 CSV 即可結束），不需要 rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
