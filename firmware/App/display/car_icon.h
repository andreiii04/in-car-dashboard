//
// car icon module - public interface
//
// - the two outlines on screen 2: a boxy off-roader from the side for pitch,
//   and from behind for roll, both with a spare wheel on the back door
// - each one is a short list of shapes (polygons, lines, discs) in its own
//   coordinates, turned and scaled when it is drawn, so one table works at
//   any angle - no stored bitmap
// - draws through gfx, so it is called from inside the paint callback only;
//   no HAL, renders on the mac with the rest of the screen
//

#ifndef CAR_ICON_H
#define CAR_ICON_H

typedef enum {
    CAR_ICON_SIDE = 0,   // facing right - nose up turns it anticlockwise
    CAR_ICON_REAR,       // seen from behind - its left is the screen's left
} car_icon_t;

// gx, gy: the point on the ground under the middle of the car, in pixels;
// angle_deg turns it clockwise on the screen (y points down)
void car_icon_draw(car_icon_t which, float gx, float gy, float angle_deg);

#endif // CAR_ICON_H
