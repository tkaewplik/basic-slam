import cv2
import numpy as np

def create_test_video(output_path):
    width, height = 640, 480
    fps = 30
    duration_sec = 2
    
    # Try different codecs
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    out = cv2.VideoWriter(output_path, fourcc, fps, (width, height))
    
    if not out.isOpened():
        print("mp4v failed, trying avc1")
        fourcc = cv2.VideoWriter_fourcc(*'avc1')
        out = cv2.VideoWriter(output_path, fourcc, fps, (width, height))
        
    if not out.isOpened():
        print("Failed to open video writer")
        return

    frames = fps * duration_sec
    for i in range(frames):
        # Create a frame with moving shapes
        frame = np.zeros((height, width, 3), dtype=np.uint8)
        
        # Background color change
        frame[:] = (i % 255, (i*2) % 255, (i*3) % 255)
        
        # Moving circle
        cx = int(width/2 + 100 * np.sin(i * 0.1))
        cy = int(height/2 + 100 * np.cos(i * 0.1))
        cv2.circle(frame, (cx, cy), 50, (0, 255, 255), -1)
        
        # Moving rectangle
        rx = int(width/2 - 100 * np.cos(i * 0.1))
        ry = int(height/2 - 100 * np.sin(i * 0.1))
        cv2.rectangle(frame, (rx-30, ry-30), (rx+30, ry+30), (255, 0, 255), -1)
        
        # Add text
        cv2.putText(frame, f"Frame: {i}", (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        
        out.write(frame)
        
    out.release()
    print(f"Video saved to {output_path}")

if __name__ == "__main__":
    create_test_video("data/test_video.mp4")
