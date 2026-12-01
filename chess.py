import cv2
import numpy as np

# 棋盘格参数：12行 × 9列 格子 → 内角点 (8, 11)
PATTERN_SIZE = (8, 11)  # 列数, 行数

cap = cv2.VideoCapture(0)
if not cap.isOpened():
    print("无法打开摄像头")
    exit()

print("按 'q' 退出测试")

while True:
    ret, frame = cap.read()
    if not ret:
        break
    
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ret, corners = cv2.findChessboardCorners(gray, PATTERN_SIZE, None)
    
    if ret:
        cv2.drawChessboardCorners(frame, PATTERN_SIZE, corners, ret)
        cv2.putText(frame, "DETECTED!", (10, 30), 
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        print("✅ 检测到棋盘格")
    else:
        cv2.putText(frame, "NOT DETECTED", (10, 30), 
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
    
    cv2.imshow("Chessboard Test", frame)
    
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
