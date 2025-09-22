#include "MPU6050_6Axis_MotionApps20.h"
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <TFT_eSPI.h>
#include "../lib/cglm/include/cglm/cglm.h"

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_DC     4
#define OLED_CS     5
SPIClass vspi(VSPI);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT,
  &vspi, OLED_DC, -1, OLED_CS);
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite sprite = TFT_eSprite(&tft);
MPU6050 mpudev; // I2C

const float vertices[12 * 2 * 3] = {
	-0.5, -0.5, -0.5,
	 0.5, -0.5, -0.5,

	 0.5, -0.5, -0.5,
	 0.5,  0.5, -0.5,

	 0.5,  0.5, -0.5,
	-0.5,  0.5, -0.5,

	-0.5,  0.5, -0.5,
	-0.5, -0.5, -0.5,

	-0.5, -0.5,  0.5,
	 0.5, -0.5,  0.5,

	 0.5, -0.5,  0.5,
	 0.5,  0.5,  0.5,

	 0.5,  0.5,  0.5,
	-0.5,  0.5,  0.5,

	-0.5,  0.5,  0.5,
	-0.5, -0.5,  0.5,

	-0.5, -0.5, -0.5,
	-0.5, -0.5,  0.5,

	 0.5, -0.5, -0.5,
	 0.5, -0.5,  0.5,

	 0.5,  0.5, -0.5,
	 0.5,  0.5,  0.5,

	-0.5,  0.5, -0.5,
	-0.5,  0.5,  0.5,
};

mat4 projection1, projection2;
float angle = 20.0;
uint64_t systemTime = 0;

bool init_success = false;

uint16_t packetSize;
uint8_t FIFOBuffer[42];

Quaternion q;
VectorFloat gravity;
float ypr[3];  

// Fractional part of x
float fpart(float x) {
  return x - std::floor(x);
}

float rfpart(float x) {
  return 1.0f - fpart(x);
}

template <typename A, typename F, typename B> static inline uint16_t
fastBlenda(A alpha, F fgc, B bgc)
{
  // Split out and blend 5-bit red and blue channels
  uint32_t rxb = bgc & 0xF81F;
  rxb += ((fgc & 0xF81F) - rxb) * (alpha >> 2) >> 6;
  // Split out and blend 6-bit green channel
  uint32_t xgx = bgc & 0x07E0;
  xgx += ((fgc & 0x07E0) - xgx) * alpha >> 8;
  // Recombine channels
  return (rxb & 0xF81F) | (xgx & 0x07E0);
}

void drawPixel(int x, int y, float brightness) {
  uint8_t b = (uint8_t)((1.0f - brightness) * 255.0f);
  sprite.drawPixel(x, y, fastBlenda(b, TFT_WHITE, TFT_BLACK));
}

void plot(int xx, int x, int y, float b, int xxx) {
  drawPixel(x, y, 1.0f - b);
}

void swap(int* a , int* b)
{
    int temp = *a;
    *a = *b;
    *b = temp;
}

// returns absolute value of number
float absolute(float x)
{
    if (x < 0) return -x;
    else return x;
}

// returns integer part of a floating point number
int iPartOfNumber(float x)
{
    return (int)x;
}

// rounds off a number
int roundNumber(float x)
{
    return iPartOfNumber(x + 0.5);
}

// returns fractional part of a number
float fPartOfNumber(float x)
{
    if (x > 0) return x - iPartOfNumber(x);
    else return x - (iPartOfNumber(x)+1);
}

// returns 1 - fractional part of number
float rfPartOfNumber(float x)
{
    return 1 - fPartOfNumber(x);
}

void drawLine(int disp, float x, float y, float xd, float yd) {
  if (disp == 0) {
    int32_t X0, Y0, X1, Y1;
    X0 = static_cast<int32_t>((x + 1.0f) / 2.0f * 127.0f);
    Y0 = static_cast<int32_t>((y * (-1.0f) + 1.0f) / 2.0f * 63.0f);
    X1 = static_cast<int32_t>((xd + 1.0f) / 2.0f * 127.0f);
    Y1 = static_cast<int32_t>((yd * (-1.0f) + 1.0f) / 2.0f * 63.0f);
    display.drawLine(X0, Y0, X1, Y1, SSD1306_WHITE);
  } else {
    int32_t x0, y0, x1, y1;
    x0 = static_cast<int32_t>((x + 1.0f) / 2.0f * 127.0f);
    y0 = static_cast<int32_t>((y * (-1.0f) + 1.0f) / 2.0f * 159.0f);
    x1 = static_cast<int32_t>((xd + 1.0f) / 2.0f * 127.0f);
    y1 = static_cast<int32_t>((yd * (-1.0f) + 1.0f) / 2.0f * 159.0f);

    /*int steep = absolute(y1 - y0) > absolute(x1 - x0);

    // swap the co-ordinates if slope > 1 or we
    // draw backwards
    if (steep)
    {
        swap(&x0, &y0);
        swap(&x1, &y1);
    }
    if (x0 > x1)
    {
        swap(&x0, &x1);
        swap(&y0, &y1);
    }

    // compute the slope
    float dx = x1 - x0;
    float dy = y1 - y0;
    float gradient = dy / dx;
    if (dx == 0.0)
        gradient = 1;

    int xpxl1 = x0;
    int xpxl2 = x1;
    float intersectY = y0;

    // main loop
    if (steep)
    {
        int x;
        for (x = xpxl1; x <= xpxl2; x++)
        {
            // pixel coverage is determined by fractional
            // part of y co-ordinate
            drawPixel(iPartOfNumber(intersectY), x,
                rfPartOfNumber(intersectY));
            drawPixel(iPartOfNumber(intersectY) - 1, x,
                fPartOfNumber(intersectY));
            intersectY += gradient;
        }
    }
    else
    {
        int x;
        for (x = xpxl1; x <= xpxl2; x++)
        {
            // pixel coverage is determined by fractional
            // part of y co-ordinate
            drawPixel(x, iPartOfNumber(intersectY),
                rfPartOfNumber(intersectY));
            drawPixel(x, iPartOfNumber(intersectY) - 1,
                fPartOfNumber(intersectY));
            intersectY += gradient;
        }
    }*/
    
    int renderer = 0, color = 0;

    bool steep = std::abs(y1 - y0) > std::abs(x1 - x0);

    if (steep) {
        std::swap(x0, y0);
        std::swap(x1, y1);
    }

    if (x0 > x1) {
        std::swap(x0, x1);
        std::swap(y0, y1);
    }

    float dx = x1 - x0;
    float dy = y1 - y0;
    float gradient = dx == 0.0f ? 1.0f : dy / dx;

    // First endpoint
    float xend = std::round(x0);
    float yend = y0 + gradient * (xend - x0);
    float xgap = rfpart(x0 + 0.5f);
    int xpxl1 = static_cast<int>(xend);
    int ypxl1 = static_cast<int>(yend);

    if (steep) {
        plot(renderer, ypxl1,   xpxl1, rfpart(yend) * xgap, color);
        plot(renderer, ypxl1+1, xpxl1,  fpart(yend) * xgap, color);
    } else {
        plot(renderer, xpxl1, ypxl1,   rfpart(yend) * xgap, color);
        plot(renderer, xpxl1, ypxl1+1, fpart(yend) * xgap, color);
    }

    float intery = yend + gradient;

    // Second endpoint
    xend = std::round(x1);
    yend = y1 + gradient * (xend - x1);
    xgap = fpart(x1 + 0.5f);
    int xpxl2 = static_cast<int>(xend);
    int ypxl2 = static_cast<int>(yend);

    if (steep) {
        plot(renderer, ypxl2,   xpxl2, rfpart(yend) * xgap, color);
        plot(renderer, ypxl2+1, xpxl2,  fpart(yend) * xgap, color);
    } else {
        plot(renderer, xpxl2, ypxl2,   rfpart(yend) * xgap, color);
        plot(renderer, xpxl2, ypxl2+1, fpart(yend) * xgap, color);
    }

    // Main loop
    if (steep) {
        for (int x = xpxl1 + 1; x < xpxl2; ++x) {
            plot(renderer, static_cast<int>(intery),     x, rfpart(intery), color);
            plot(renderer, static_cast<int>(intery)+1, x,  fpart(intery), color);
            intery += gradient;
        }
    } else {
        for (int x = xpxl1 + 1; x < xpxl2; ++x) {
            plot(renderer, x, static_cast<int>(intery),     rfpart(intery), color);
            plot(renderer, x, static_cast<int>(intery)+1, fpart(intery), color);
            intery += gradient;
        }
    }
  }
}

void drawCube(int disp, float x, float y, float z, Quaternion q, int rot = 0)
{
  vec3 pos = {x, y, z};
  vec3 rotAxisX = {1.0f, 0.0f, 0.0f};
  vec3 rotAxisY = {0.0f, 1.0f, 0.0f};
  vec3 rotAxisZ = {0.0f, 0.0f, 1.0f};

  mat4 transform;
  mat4 rotationMatrix;
  vec4 rotation{q.y, -q.x, -q.z, q.w};
  mat4 mvp;
  glm_mat4_identity(transform);
  glm_translate(transform, pos);
  glm_quat_mat4(rotation, rotationMatrix);
  glm_mul(transform, rotationMatrix, mvp);
  if (rot) {
    glm_rotate(mvp, M_PI / 12, rotAxisY);
    glm_rotate(mvp, M_PI / 12, rotAxisX);
  }
  if (disp == 0)
    glm_mat4_mul(projection1, mvp, mvp);
  else
    glm_mat4_mul(projection2, mvp, mvp);

  // glm_rotate(transform, rotx, rotAxisX);
  // glm_rotate(transform, roty, rotAxisY);
  // glm_rotate(transform, rotz, rotAxisZ);

  for (uint32_t i = 0; i < 12; i++)
  {
    uint32_t offset = i * 2 * 3;
    vec4 beg = {vertices[offset + 0], vertices[offset + 1], vertices[offset + 2], 1.0f};
    vec4 end = {vertices[offset + 3], vertices[offset + 4], vertices[offset + 5], 1.0f};

    glm_mat4_mulv(mvp, beg, beg);
    glm_mat4_mulv(mvp, end, end);

    vec2 beg2D = {beg[0] / beg[3], beg[1] / beg[3]};
    vec2 end2D = {end[0] / end[3], end[1] / end[3]};

    drawLine(disp, beg2D[0], beg2D[1], end2D[0], end2D[1]);
  }
}

void setup() {
  Serial.begin(9600);

  glm_perspective(glm_rad(25.0f), 128.0f / 64.0f, 0.1f, 100.0f, projection1);
  glm_perspective(glm_rad(25.0f), 128.0f / 160.0f, 0.1f, 100.0f, projection2);

  tft.init();
  tft.setRotation(0);
  tft.setTextFont(2);

  sprite.createSprite(128, 160);

  if(!display.begin(SSD1306_SWITCHCAPVCC)) {
    Serial.println(F("SSD1306 allocation failed"));
  }

  Wire.begin(13, 15);

  mpudev.initialize();

  if (!mpudev.testConnection()) {
      Serial.println("Connection to mpu failed");
      return;
  }

  if (mpudev.dmpInitialize()) {
      Serial.print("mpu: DMP Initialization failed");
      return;
  }

  //mpudev.CalibrateAccel(10);
  //mpudev.CalibrateGyro(10);
  mpudev.setDMPEnabled(true);
  packetSize = mpudev.dmpGetFIFOPacketSize();

  init_success = true;
  Serial.println("Init suceeded");
}

void loop() {
  if (init_success) {
    if (mpudev.dmpGetCurrentFIFOPacket(FIFOBuffer)) {
    mpudev.dmpGetQuaternion(&q, FIFOBuffer);
    mpudev.dmpGetGravity(&gravity, &q);
    mpudev.dmpGetYawPitchRoll(ypr, &q, &gravity);
    }
  } else {
    vec3 axis = {1.0f, 0.6f, 0.1f}; // X-axis
    float angle = (float)systemTime / 1000000.0f; // 45 degrees in radians

    versor qq;
    glm_quatv(qq, angle, axis);
    q.x = qq[0];
    q.y = qq[1];
    q.z = qq[2];
    q.w = qq[3];
  }

  uint64_t currentTime = esp_timer_get_time();
  uint32_t dTime = currentTime - systemTime;
  systemTime = currentTime;

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(0, 0);
  display.setCursor(0, 0);
  display.println(q.x);
  display.println(q.y);
  display.println(q.z);
  display.println(q.w);
  display.print("FPS: ");
  display.println(1000000 / dTime);

  drawCube(0, 0.0f, -0.1, -4.2f, q);
  /*drawCube(-3.8f, 0.0, -11.0f, angle + 30.0, 0.2f, 0.6f, 0.3f);
  drawCube(2.5f, 0.0, -8.0f, angle, 0.9f, 0.3f, 0.7f);*/

  display.display();

  sprite.fillSprite(TFT_BLACK); 
  drawCube(1, 0.0f, 0.0f, -6.2f, q, 1);
  sprite.pushSprite(0, 0); 
}
