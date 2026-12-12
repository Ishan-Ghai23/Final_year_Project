import tkinter as tk
import math

class ArrowApp:
    def __init__(self, root):
        self.root = root
        self.root.title("Rotating Arrow (Compass-like)")
        
        self.canvas = tk.Canvas(root, width=400, height=400)
        self.canvas.pack()
        
        # Starting coordinates of the arrow
        self.center_x = 200
        self.center_y = 200
        self.arrow_length = 100
        
        # Initial angle (0 degrees is pointing right)
        self.angle = 0
        
        # Create the arrow (initially pointing to the right)
        self.arrow = self.create_arrow(self.angle)
        
        # Bind keys to control the rotation
        self.root.bind("<w>", self.rotate_left)
        self.root.bind("<d>", self.rotate_right)
        self.root.bind("<a>", self.rotate_up)
        self.root.bind("<x>", self.rotate_down)
    
    def create_arrow(self, angle):
        # Convert the angle to radians
        angle_rad = math.radians(angle)
        
        # Calculate the arrow's end coordinates based on the angle
        end_x = self.center_x + self.arrow_length * math.cos(angle_rad)
        end_y = self.center_y - self.arrow_length * math.sin(angle_rad)
        
        # Create the arrow (a line from center to the calculated end point)
        return self.canvas.create_line(self.center_x, self.center_y, end_x, end_y, arrow=tk.LAST)
    
    def rotate_left(self, event):
        self.angle -= 10
        self.update_arrow()
    
    def rotate_right(self, event):
        self.angle += 10
        self.update_arrow()
    
    def rotate_up(self, event):
        self.angle -= 1
        self.update_arrow()
    
    def rotate_down(self, event):
        self.angle += 1
        self.update_arrow()
    
    def update_arrow(self):
        # Delete the old arrow and create a new one with the updated angle
        self.canvas.delete(self.arrow)
        self.arrow = self.create_arrow(self.angle)

# Create the main window
root = tk.Tk()

# Create and run the application
app = ArrowApp(root)
root.mainloop()
