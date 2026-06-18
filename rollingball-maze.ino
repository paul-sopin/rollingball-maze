#include "FastIMU.h"
#include <LedControl.h>

MPU6500 IMU;
calData calib = { 0 };
AccelData accelData;

LedControl lc = LedControl(12, 13, 10, 1); // DIN, CLK, CS, number of devices
byte maze[8][8];
int ball_row = 0;
int ball_col = 0;
unsigned long lastMoveTime = 0;
const unsigned long MOVE_DELAY = 250; // ms between steps

void setup() {
    Serial.begin(115200);
    Wire.begin();
    IMU.init(calib, 0x68);
    randomSeed(analogRead(A0)); 

    lc.shutdown(0, false);
    lc.setIntensity(0, 0);
    lc.clearDisplay(0);
    resetMaze();
}

void resetMaze() {
    ball_row = 0;
    ball_col = 0;
    for (int row = 0; row < 8; row++) {
        lc.setRow(0, row, 0xFF);  // 0xFF means all 8 columns
        for (int col = 0; col < 8; col++) {
            maze[row][col] = 1;
        }
    }
    pathSearch(0, 0);
}

void pathSearch(int row, int col) {
    maze[row][col] = 0; // mark as visited
    lc.setLed(0, row, col, false);
    delay(50);
    while (true) {
    int possible_moves = 4;
    byte moves[4] = {1, 1, 1, 1}; // up, down, left, right

    if (row < 2 || maze[row-2][col] == 0) {moves[0] = 0; possible_moves--;} // up
    if (row > 5 || maze[row+2][col] == 0) {moves[1] = 0; possible_moves--;} // down
    if (col < 2 || maze[row][col-2] == 0) {moves[2] = 0; possible_moves--;} // left
    if (col > 5 || maze[row][col+2] == 0) {moves[3] = 0; possible_moves--;} // right

    if (possible_moves == 0) {
        return; // dead end
    }
    else {
        int move = random(1, possible_moves + 1);
        for (int i = 0; i < 4; i++) {
            if (moves[i] == 1) {
                move--;
                if (move == 0) {
                    if (i == 0) { // up
                        maze[row-1][col] = 0; // remove wall
                        lc.setLed(0, row-1, col, false);
                        delay(50);
                        pathSearch(row-2, col);
                    }
                    else if (i == 1) { // down
                        maze[row+1][col] = 0; // remove wall
                        lc.setLed(0, row+1, col, false);
                        delay(50);
                        pathSearch(row+2, col);
                    }
                    else if (i == 2) { // left
                        maze[row][col-1] = 0; // remove wall
                        lc.setLed(0, row, col-1, false);
                        delay(50);
                        pathSearch(row, col-2);
                    }
                    else if (i == 3) { // right
                        maze[row][col+1] = 0; // remove wall
                        lc.setLed(0, row, col+1, false);
                        delay(50);
                        pathSearch(row, col+2);
                    }
                    break;
                }
            }
        }
    }
}

}

void loop() {
    IMU.update();
    IMU.getAccel(&accelData);
    float roll = atan2(accelData.accelY, sqrt(accelData.accelX * accelData.accelX + accelData.accelZ * accelData.accelZ)) / PI * 2;
    float pitch = atan2(accelData.accelX, sqrt(accelData.accelY * accelData.accelY + accelData.accelZ * accelData.accelZ)) / PI * 2;
    bool ballBlink = (millis() / 150) % 2;   
    bool goalBlink = (millis() / 500) % 2;
    lc.setLed(0, ball_row, ball_col, false); // turn off cur pos
    if (millis() - lastMoveTime >= MOVE_DELAY) {
        if (ball_col + 1 < 8 && roll > 0.3 && maze[ball_row][ball_col + 1] == 0) { // tilt right
            ball_col++;
        } else if (ball_col - 1 >= 0 && roll < -0.3 && maze[ball_row][ball_col - 1] == 0) { // tilt left
            ball_col--;
        }
        if (ball_row - 1 >= 0 && pitch > 0.3 && maze[ball_row - 1][ball_col] == 0) { // tilt up
            ball_row--;
        } else if (ball_row + 1 < 8 && pitch < -0.3 && maze[ball_row + 1][ball_col] == 0) { // tilt down
            ball_row++;
        }
        lastMoveTime = millis();
    }
    Serial.println("Roll: " + String(roll) + " Pitch: " + String(pitch));
    lc.setLed(0, ball_row, ball_col, ballBlink);
    lc.setLed(0, 6, 6, goalBlink);
    if (ball_row == 6 && ball_col == 6) { //reset
        delay(1000);
        resetMaze();
    }
}
