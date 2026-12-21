import argparse
import os
import cv2
from ultralytics import YOLO


def predict_and_draw(model_path, input_image, output_image, conf_threshold=0.5, imgsz=640, show_image=False):
    """
    Predict objects in a single image using a YOLOv8 model and draw bounding boxes.

    Args:
        model_path (str): Path to the trained model weights (.pt file).
        input_image (str): Path to the input image.
        output_image (str): Path to save the output image with bounding boxes.
        conf_threshold (float): Confidence threshold for detections (0-1).
        imgsz (int): Image size for inference (matches training size).
        show_image (bool): If True, display the result using OpenCV.
    """
    model = YOLO(model_path)

    if not os.path.exists(input_image):
        raise FileNotFoundError(f"Input image not found at: {input_image}")

    results = model.predict(
        source=input_image,
        conf=conf_threshold,
        imgsz=imgsz,
    )

    img = cv2.imread(input_image)
    if img is None:
        raise ValueError(f"Failed to load image: {input_image}")

    result = results[0]
    boxes = result.boxes

    for box in boxes:
        cls_id = int(box.cls)
        label = model.names[cls_id]
        conf = box.conf.item()
        x_min, y_min, x_max, y_max = map(int, box.xyxy[0])

        cv2.rectangle(img, (x_min, y_min), (x_max, y_max), (0, 255, 0), 2)
        text = f"{label} {conf:.2f}"
        cv2.putText(
            img, text, (x_min, y_min - 10),
            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2
        )
        print(f"Detected: {label}, Confidence: {conf:.3f}, Box: [{x_min}, {y_min}, {x_max}, {y_max}]")

    cv2.imwrite(output_image, img)
    print(f"Output saved to: {output_image}")

    if show_image:
        cv2.imshow("Prediction", img)
        cv2.waitKey(0)
        cv2.destroyAllWindows()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Run YOLOv8 inference on a single image.')
    parser.add_argument('--model', default='../mine_detector/best.pt', help='Path to trained YOLO .pt weights')
    parser.add_argument('--input', required=True, help='Path to input image')
    parser.add_argument('--output', default='predicted_image.jpg', help='Path to save output image')
    parser.add_argument('--conf', type=float, default=0.5, help='Confidence threshold')
    parser.add_argument('--imgsz', type=int, default=640, help='Inference image size')
    parser.add_argument('--show', action='store_true', help='Display result window')
    args = parser.parse_args()

    predict_and_draw(
        model_path=args.model,
        input_image=args.input,
        output_image=args.output,
        conf_threshold=args.conf,
        imgsz=args.imgsz,
        show_image=args.show,
    )
