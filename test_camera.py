import cv2
import time
# 打开摄像头（0 = /dev/video0）
cap = cv2.VideoCapture(0, cv2.CAP_V4L2)  # 推荐在Linux下加 CAP_V4L2


# 设置格式为 MJPEG
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))

# 设置分辨率和帧率
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)   # 宽度
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)   # 高度
cap.set(cv2.CAP_PROP_FPS, 120)             # 帧率

# 确认设置是否成功
print("Width:", cap.get(cv2.CAP_PROP_FRAME_WIDTH))
print("Height:", cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
print("FPS:", cap.get(cv2.CAP_PROP_FPS))

if not cap.isOpened():
    print("无法打开摄像头")
    exit()

p_time = time.time()

while True:
    ret, frame = cap.read()
    if not ret:
        print("无法获取画面")
        break
    c_time = time.time()
    fps = 1 / (c_time - p_time)
    p_time = c_time
    cv2.putText(frame,f"FPS:{fps}",(10,10),cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
    cv2.imshow("UVC Camera", frame)

    # 按 q 退出
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()