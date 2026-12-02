#!/usr/bin/env python3
"""
Joystick Mode Cycler for QuadX Robot

Cycles through robot modes (REST → TROT → CRAWL → STAND) when a button is pressed.
Uses button 1 (B/Circle on right side of controller).
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from quadx_msgs.msg import RobotModeCommand


class JoyModeCycler(Node):
    def __init__(self):
        super().__init__('joy_mode_cycler')
        
        # Mode cycle order
        self.modes = ['REST', 'TROT', 'CRAWL', 'STAND']
        self.current_mode_index = 0
        
        # Button configuration (button 0 based on logs)
        self.mode_button = 0
        self.button_pressed = False
        
        # Publishers and subscribers
        self.mode_pub = self.create_publisher(RobotModeCommand, 'robot_mode', 10)
        self.joy_sub = self.create_subscription(Joy, 'joy', self.joy_callback, 10)
        
        self.get_logger().info('Joy Mode Cycler started')
        self.get_logger().info(f'Press button {self.mode_button} to cycle modes: {" → ".join(self.modes)}')
    
    def joy_callback(self, msg):
        """Handle joystick input"""
        # Check if mode button was pressed (rising edge detection)
        if len(msg.buttons) > self.mode_button:
            button_state = msg.buttons[self.mode_button]
            
            # Detect button press (0 → 1 transition)
            if button_state == 1 and not self.button_pressed:
                self.button_pressed = True
                self.cycle_mode()
            elif button_state == 0:
                self.button_pressed = False
                self.button_pressed = False
    
    def cycle_mode(self):
        """Cycle to next mode and publish"""
        # Move to next mode
        self.current_mode_index = (self.current_mode_index + 1) % len(self.modes)
        new_mode = self.modes[self.current_mode_index]
        
        # Publish mode command
        cmd = RobotModeCommand()
        cmd.robot_id = 1
        cmd.mode = new_mode
        self.mode_pub.publish(cmd)
        
        self.get_logger().info(f'Mode changed to: {new_mode}')


def main(args=None):
    rclpy.init(args=args)
    node = JoyModeCycler()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
