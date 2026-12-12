import cv2
import os
import mediapipe as mp
# Attempt to open /dev/video0 first
cap = cv2.VideoCapture(0, cv2.CAP_V4L2)

if not cap.isOpened():
    print("❌ Error: Could not open /dev/video0. Trying /dev/video1 instead.")
    cap = cv2.VideoCapture(1, cv2.CAP_V4L2)  # Fall back to video1

if not cap.isOpened():
    print("❌ Error: Failed to open both cameras.")
    exit()


while True:
    ret, img = cap.read()

    if not ret or img is None:
        print("❌ Error: Failed to grab frame.")
        continue

    cv2.imshow("Image", img)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
