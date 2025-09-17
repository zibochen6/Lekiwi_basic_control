#采集图片数据集
import cv2
import os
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
# 创建img目录（如果不存在）
if not os.path.exists('./img'):
    os.makedirs('./img')

i = 1  # 将计数器移到循环外面

while True:
    ret,img = cap.read()
    if not ret:
        break
    cv2.imshow("img",img)
    
    key = cv2.waitKey(1) & 0xFF  # 只调用一次waitKey
    if key == ord('q'):
        break
    elif key == ord('s'):
        cv2.imwrite(f"./img/{i}.png",img)
        print(f"保存 {i}.png")
        i += 1
cap.release()
cv2.destroyAllWindows()

