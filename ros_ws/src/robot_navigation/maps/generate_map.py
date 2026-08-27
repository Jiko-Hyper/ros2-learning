from pathlib import Path

#地图边长
MAP_LENGTH = 2.4
#像素表示的长度 m
RESOLUTION = 0.01
#行列像素个数
WIDTH = int(round(MAP_LENGTH / RESOLUTION))
HEIGHT = int(round(MAP_LENGTH / RESOLUTION))
#Gazebo到py的左边变换
ORIGIN_X = -1.2
ORIGIN_Y = -1.2
#像素点的集合
pix = bytearray()
#像素点的灰度
AVAILABLE = 254
OCCUPIED = 0
#可通行路段
AVAIL_1 = 0.2
AVAIL_2 = 0.55

def generate_map():
    for row in range(HEIGHT):
        y = (HEIGHT - row - 0.5) * RESOLUTION + ORIGIN_Y
        for col in range(WIDTH):
            x = (col + 0.5) * RESOLUTION + ORIGIN_X
            if(abs(x) < AVAIL_1 or(MAP_LENGTH / 2 - AVAIL_2) < abs(x) < MAP_LENGTH / 2
               or abs(y) < AVAIL_1 or (MAP_LENGTH / 2 - AVAIL_2) < abs(y) < MAP_LENGTH / 2):
                inside_lane =  True
            else:
                inside_lane = False

            on_border = (
                row == 0
                or row == HEIGHT - 1
                or col == 0
                or col == WIDTH - 1
            )

            if inside_lane and not on_border:
                pix.append(AVAILABLE)
            else:
                pix.append(OCCUPIED)

generate_map()
output_path = Path(__file__).with_name("competition_map.pgm")

# P5表示二进制PGM格式
with output_path.open("wb") as file:
    file.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii"))
    file.write(pix)

print(f"Map generated: {output_path}")
print(f"Map size: {WIDTH} x {HEIGHT} pixels")
print(f"Physical size: {MAP_LENGTH} x {MAP_LENGTH} m")

