
import numpy as np
import time
from tqdm import tqdm

from arm import Arm
from bipolar_lgpio_class import Motor
from servo_class import Servo
import image_to_vector as imv

if __name__ == '__main__':
    name = "square.png"
    drawsize = np.array([15, 10])
    start = np.array([35, 15])
    offset = np.array([25.4 - drawsize[0] / 2, 20.32 + drawsize[1] / 2])
    end = np.array([35, 0])

    m1 = Motor(step=19,direction=13,enable=12,ms1=16,ms2=17,ms3=20)
    m2 = Motor(step=18,direction=24,enable=4,ms1=21,ms2=22,ms3=27)
    servo = Servo(pin=23, min_angle=0, max_angle=180, up_angle=180, down_angle=0)

    arm = Arm(25.4, 20.32, m1, m2, servo)

    start_time = time.perf_counter()
    image = imv.load_image(name)
    list, vector = imv.image_to_vector(image)
    paths = imv.to_polylines(list)
    end_time = time.perf_counter()
    print(f"Generated paths in {end_time - start_time:.6f} sec")

    imshape = image.shape[:2]

    # print(f"Homing")

    # arm.move(start[0], start[1])

    print(f"Start path")
    for pathnum, path in enumerate(tqdm(paths, desc="Total progress")):
        last_idx = len(path) - 1

        for i, point in enumerate(tqdm(path, desc="Path progress", leave=False)):
            robopoint = (point * (drawsize / imshape))
            x = robopoint[1] + offset[0]
            y = -robopoint[0] + offset[1]
            arm.move(x, y)
            # print(f"x: {x}, y:{y}")
            # time.sleep(0.001)

            if i == 0:
                arm.penDown()
            elif i == last_idx:
                arm.penUp()

    # Present work
    # arm.move(end[0], end[1])

    arm.stop()
    print(f"Done")

