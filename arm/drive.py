
import numpy as np
import time
from tqdm import tqdm

from arm import Arm
from bipolar_lgpio_class import Motor
from servo_class import Servo
import image_to_vector as imv

if __name__ == '__main__':
    name = "elephantorigonal.jpg"
    scale = 16
    a1 = 20.32
    a2 = 25.4
    drawsize = np.array([scale, scale])
    start = np.array([35, 15])
    offset = np.array([a1 +3 - drawsize[0] / 2, a2 -7.5 - drawsize[1] / 2])
    end = np.array([35, 0])

    m1 = Motor(step=19,direction=13,enable=12,ms1=16,ms2=17,ms3=20)
    m2 = Motor(step=18,direction=24,enable=4,ms1=21,ms2=22,ms3=27)
    servo = Servo(pin=23, min_angle=0, max_angle=180, up_angle=180, down_angle=20)

    arm = Arm(a1, a2, m1, m2, servo)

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

    # Not an actual home. This is just to help mitigate errors caused by
    # moving the arm by hand
    print(f"Homing")
    arm.move(15, 20)
    arm.move(a1, a2)

    # print(paths)
    start_time = time.perf_counter()
    robopaths = arm.scaleToRobot(paths=paths, imshape=imshape, drawsize=drawsize, offset=offset)
    robocommands = arm.generateCommands(robopaths)
    end_time = time.perf_counter()
    print(f"Generated commands in {end_time - start_time:.6f} sec")
    # exit()

    # arm.previewCommands(robocommands)
    # exit()
    print(f"Start drawing")
    start_time = time.perf_counter()
    arm.executeCommands(robocommands)
    end_time = time.perf_counter()
    print(f"Finished drawing in {end_time - start_time:.6f} sec")

    print(f"Present Work")
    arm.move(end[0], end[1])

    arm.stop()
    print(f"Done")

