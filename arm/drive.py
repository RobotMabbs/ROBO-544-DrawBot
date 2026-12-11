
import numpy as np
import time
from tqdm import tqdm

from arm import Arm
from bipolar_lgpio_class import Motor
from servo_class import Servo
import image_to_vector as imv

if __name__ == '__main__':
    name = "smile.png"
    scale = 15
    drawsize = np.array([1.5 * scale, scale])
    start = np.array([35, 15])
    offset = np.array([25.4 - drawsize[0] / 2, 20.32 - drawsize[1] / 2])
    end = np.array([35, 0])

    m1 = Motor(step=19,direction=13,enable=12,ms1=16,ms2=17,ms3=20)
    m2 = Motor(step=18,direction=24,enable=4,ms1=21,ms2=22,ms3=27)
    servo = Servo(pin=23, min_angle=0, max_angle=180, up_angle=180, down_angle=0)

    arm = Arm(25.4, 20.32, m1, m2, servo)

    start_time = time.perf_counter()
    image = imv.load_image(name)
    end_time = time.perf_counter()
    print(f"Loaded {name} in {end_time - start_time:.6f} sec")

    start_time = time.perf_counter()
    list, vector = imv.image_to_vector(image)
    paths = imv.to_polylines(list, samples=10)
    end_time = time.perf_counter()

    print(f"{len(paths)} strokes, {sum(len(p) for p in paths)} points")
    print(f"Generated paths in {end_time - start_time:.6f} sec")

    imshape = image.shape[:2]

    # print(f"Homing")
    # arm.move(start[0], start[1])

    print(f"Start path")
    # print(paths)
    robopaths = arm.scaleToRobot(paths=paths, imshape=imshape, drawsize=drawsize, offset=offset)
    robocommands = arm.generateCommands(robopaths)

    # arm.previewCommands(robocommands)
    # exit()

    arm.executeCommands(robocommands)

    # print(f"Present Work")
    # arm.move(end[0], end[1])

    arm.stop()
    print(f"Done")

