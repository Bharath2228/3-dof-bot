import cv2
import numpy as np


class BlockDetector:
    def __init__(
        self,
        red_ranges=None,
        blue_range=None,
        green_range=None,
        yellow_range=None,
        ref_u=291,
        ref_v=225,
        ref_x=0.1,
        ref_y=1.5,
        scale_x=-135.0,
        scale_y=-132.0,
        min_contour_area=50,
        max_contour_area=600,
    ):
        self.red_ranges = red_ranges or (
            (np.array([0, 100, 100]), np.array([10, 255, 255])),
            (np.array([170, 100, 100]), np.array([180, 255, 255])),
        )
        self.blue_range = blue_range or (np.array([100, 100, 100]), np.array([130, 255, 255]))
        self.green_range = green_range or (np.array([40, 100, 100]), np.array([80, 255, 255]))
        self.yellow_range = yellow_range or (np.array([20, 100, 100]), np.array([35, 255, 255]))

        self.ref_u = ref_u
        self.ref_v = ref_v
        self.ref_x = ref_x
        self.ref_y = ref_y
        self.scale_x = scale_x
        self.scale_y = scale_y
        self.min_contour_area = min_contour_area
        self.max_contour_area = max_contour_area

    def find_centroids(self, hsv, lower, upper):
        mask = cv2.inRange(hsv, lower, upper)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        centroids = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self.min_contour_area or area > self.max_contour_area:
                continue
            moments = cv2.moments(contour)
            if moments['m00'] == 0:
                continue
            cx = int(moments['m10'] / moments['m00'])
            cy = int(moments['m01'] / moments['m00'])
            centroids.append((cx, cy))

        return centroids

    def detect_colors(self, hsv):
        red_centroids = (
            self.find_centroids(hsv, *self.red_ranges[0])
            + self.find_centroids(hsv, *self.red_ranges[1])
        )
        blue_centroids = self.find_centroids(hsv, *self.blue_range)
        green_centroids = self.find_centroids(hsv, *self.green_range)
        yellow_centroids = self.find_centroids(hsv, *self.yellow_range)
        return {
            'red': red_centroids,
            'blue': blue_centroids,
            'green': green_centroids,
            'yellow': yellow_centroids,
        }

    def pixel_to_world(self, u, v):
        world_x = self.ref_x + (v - self.ref_v) / self.scale_x
        world_y = self.ref_y + (u - self.ref_u) / self.scale_y
        return world_x, world_y
