#!/usr/bin/env python3

import rospy
import matplotlib
matplotlib.use('TkAgg')  # 强制使用TkAgg后端，适合大多数Linux桌面环境
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import numpy as np
from planning.msg import trajectory, trajectoryPoint
import threading

class SimpleTrajectoryPlotter:
    def __init__(self):
        rospy.init_node('simple_trajectory_plotter', anonymous=True)
        
        # 数据存储
        self.current_trajectory = None
        self.lock = threading.Lock()
        
        # 订阅轨迹消息
        self.trajectory_sub = rospy.Subscriber('/local_trajectory', trajectory, 
                                             self.trajectory_callback, queue_size=1)
        
        # 设置matplotlib
        plt.style.use('default')
        self.fig, self.axes = plt.subplots(1, 2, figsize=(12, 5))
        self.fig.suptitle('Trajectory Analysis', fontsize=16)
        
        # 子图设置
        self.ax_vt = self.axes[0]         # v-t图
        self.ax_curvature = self.axes[1]  # 曲率-t图
        
        self.setup_axes()
        
        # 启动动画
        self.ani = animation.FuncAnimation(self.fig, self.update_plots, 
                                         interval=2000, blit=False)
        
        rospy.loginfo("Simple Trajectory Plotter initialized")
    
    def setup_axes(self):
        """设置坐标轴属性"""
        # v-t图
        self.ax_vt.set_xlabel('Time (s)')
        self.ax_vt.set_ylabel('Velocity (m/s)')
        self.ax_vt.set_title('Velocity vs Time')
        self.ax_vt.grid(True, alpha=0.3)
        
        # 曲率-t图
        self.ax_curvature.set_xlabel('Time (s)')
        self.ax_curvature.set_ylabel('Curvature (1/m)')
        self.ax_curvature.set_title('Curvature vs Time')
        self.ax_curvature.grid(True, alpha=0.3)
    
    def trajectory_callback(self, msg):
        """轨迹消息回调"""
        with self.lock:
            self.current_trajectory = msg
            rospy.loginfo(f"Received trajectory with {len(msg.trajectoryPoint)} points")
            
            # 立即触发一次绘图更新（用于首次接收数据）
            if len(msg.trajectoryPoint) > 0:
                rospy.loginfo("First trajectory received, triggering plot update")
    
    def extract_data(self, traj_msg):
        """从轨迹消息中提取数据"""
        if not traj_msg or not traj_msg.trajectoryPoint:
            return None
        
        points = traj_msg.trajectoryPoint
        
        data = {
            'time': [p.relative_time for p in points],
            'x': [p.x for p in points],
            'y': [p.y for p in points],
            'velocity': [p.velocity for p in points],
            'acceleration': [p.acceleration for p in points]
        }
        
        # 临时：如果加速度都是0，用速度差分计算
        if all(abs(a) < 1e-6 for a in data['acceleration']) and len(data['velocity']) > 1:
            rospy.logwarn("All accelerations are zero, calculating from velocity differences")
            calculated_accel = [0.0]  # 第一个点
            for i in range(1, len(data['velocity'])):
                dt = data['time'][i] - data['time'][i-1]
                if dt > 1e-6:
                    dv = data['velocity'][i] - data['velocity'][i-1]
                    calculated_accel.append(dv / dt)
                else:
                    calculated_accel.append(0.0)
            data['acceleration'] = calculated_accel
            rospy.loginfo(f"Calculated acceleration range: {min(calculated_accel):.3f} to {max(calculated_accel):.3f}")
        
        # 计算曲率
        data['curvature'] = self.calculate_curvature(data['x'], data['y'])
        
        return data
    
    def calculate_curvature(self, x, y):
        """计算轨迹曲率"""
        if len(x) < 3:
            return [0] * len(x)
        
        curvature = [0]  # 第一个点
        
        for i in range(1, len(x) - 1):
            # 使用三点法计算曲率
            x1, y1 = x[i-1], y[i-1]
            x2, y2 = x[i], y[i]
            x3, y3 = x[i+1], y[i+1]
            
            # 计算向量
            dx1, dy1 = x2 - x1, y2 - y1
            dx2, dy2 = x3 - x2, y3 - y2
            
            # 叉积和模长
            cross = dx1 * dy2 - dy1 * dx2
            norm1 = np.sqrt(dx1**2 + dy1**2)
            norm2 = np.sqrt(dx2**2 + dy2**2)
            
            if norm1 > 1e-6 and norm2 > 1e-6:
                k = cross / (norm1 * norm2 * np.sqrt(norm1 + norm2))
            else:
                k = 0
            
            curvature.append(k)
        
        curvature.append(0)  # 最后一个点
        return curvature
    
    def update_plots(self, frame):
        """更新所有图表"""
        with self.lock:
            if not self.current_trajectory:
                rospy.logdebug("No trajectory data available yet")
                return
            
            data = self.extract_data(self.current_trajectory)
            if not data:
                rospy.logdebug("Failed to extract trajectory data")
                return
            
            # 检查数据是否有效
            if not data['time'] or len(data['time']) == 0:
                rospy.logdebug("Empty trajectory data")
                return
                
            rospy.logdebug(f"Updating plots with {len(data['time'])} points")
        
        # 清除所有子图
        for ax in [self.ax_vt, self.ax_curvature]:
            ax.clear()
        
        # 重新设置坐标轴属性
        self.setup_axes()
        
        # 绘制v-t图
        self.ax_vt.plot(data['time'], data['velocity'], 'b-', linewidth=2, label='Actual Velocity')
        self.ax_vt.set_ylim(0, 8)  # 固定速度范围在0-8之间
        
        if data['velocity']:
            max_v = max(data['velocity'])
            avg_v = np.mean(data['velocity'])
            self.ax_vt.axhline(y=max_v, color='r', linestyle='--', alpha=0.7, label=f'Max: {max_v:.1f}')
            self.ax_vt.axhline(y=avg_v, color='g', linestyle='--', alpha=0.7, label=f'Avg: {avg_v:.1f}')
            
            # 添加期望速度线（假设为5 m/s，您可以通过参数服务器获取）
            desired_speed = 5.0  # 可以改为从参数服务器读取
            self.ax_vt.axhline(y=desired_speed, color='orange', linestyle=':', alpha=0.8, 
                             linewidth=2, label=f'Desired: {desired_speed:.1f}')
            
            # 显示速度达成率和时间视野信息
            final_speed = data['velocity'][-1] if data['velocity'] else 0
            max_time = max(data['time']) if data['time'] else 0
            achievement_rate = (final_speed / desired_speed) * 100 if desired_speed > 0 else 0
            
            info_text = f'Time Horizon: {max_time:.1f}s\nAchievement: {achievement_rate:.1f}%\nFinal Speed: {final_speed:.1f} m/s'
            self.ax_vt.text(0.02, 0.98, info_text, 
                          transform=self.ax_vt.transAxes, fontsize=9,
                          verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
            
            self.ax_vt.legend()
        
        # 绘制曲率图
        self.ax_curvature.plot(data['time'], data['curvature'], 'purple', linewidth=2, label='Curvature')
        self.ax_curvature.axhline(y=0, color='k', linestyle='-', alpha=0.3)
        
        # 标记高曲率区域
        if data['curvature']:
            high_curvature_threshold = 0.1  # 1/m
            high_curvature_mask = np.abs(data['curvature']) > high_curvature_threshold
            if np.any(high_curvature_mask):
                self.ax_curvature.fill_between(data['time'], data['curvature'], 0,
                                             where=high_curvature_mask, alpha=0.3, 
                                             color='orange', label='High Curvature')
                self.ax_curvature.legend()
        
        # 调整布局
        plt.tight_layout()
        
        rospy.logdebug("Plot update completed")
    
    def run(self):
        """运行绘图器"""
        rospy.loginfo("Starting simple trajectory plotter...")
        rospy.loginfo("Waiting for trajectory data on topic: /local_trajectory")
        
        # 等待第一条消息
        try:
            rospy.wait_for_message('/local_trajectory', trajectory, timeout=10.0)
            rospy.loginfo("First trajectory message received!")
        except rospy.ROSException:
            rospy.logwarn("No trajectory message received within 10 seconds")
            rospy.logwarn("Make sure your planner is running and publishing to /local_trajectory")
        
        plt.tight_layout()
        plt.show()

def main():
    try:
        plotter = SimpleTrajectoryPlotter()
        plotter.run()
    except rospy.ROSInterruptException:
        rospy.loginfo("Simple trajectory plotter shutting down...")
    except KeyboardInterrupt:
        rospy.loginfo("Simple trajectory plotter interrupted by user")

if __name__ == '__main__':
    main()