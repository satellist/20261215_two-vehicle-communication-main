"""path_generation：直接使用 overtaking_ros2（overtake 9b24294 版）的 PathGeneration。

舊版（12/10 以前）這裡會把候選取樣換成 fast_sampling 查表，因為原版每條候選取樣 ~44 ms。
新版核心已內建同樣做法（reference_lookup：弧長 -> 樣條參數查表 + 同一輪五條候選共用取樣快取），
而且載圖時就預熱所有 Numba kernel，所以不再替換；若再替換反而會吃不到新版的 reference_cache 參數。
保留這個執行檔名稱（overtake_path_generation），launch 與 GUI 不用改。
"""
import rclpy
from rclpy.executors import ExternalShutdownException

from overtaking_ros2.path_generation import PathGeneration


def main():
    rclpy.init()
    node = PathGeneration()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
