#include <Encoder.h>
#include <math.h>

// הגדרת פינים לדרייבר המנוע (H-Bridge) בהתאם למצגת המעבדה
#define enA 9        // פין PWM למהירות (חובה פין עם ~)
#define MOTOR_CW 10  // סיבוב עם כיוון השעון
#define MOTOR_CCW 11 // סיבוב נגד כיוון השעון

// הגדרת פינים לאנקודר
#define ENCODER_A 2
#define ENCODER_B 3

// יצירת אובייקט אנקודר (בהתאם לתחביר במצגת המעבדה)
Encoder myEnc(ENCODER_B, ENCODER_A);

// משתני מדידת זווית (440 פולסים לסיבוב מלא בערכה הפיזית)
long encoder_count = 0;
float current_angle = 0.0;
const float PULSES_PER_REV = 440.0;

// פרמטרי בקר ה-PID וזווית היעד (מוזנים ע"י המשתמש דרך ה-Serial Monitor)
float Kp = 0.0;
float Ki = 0.0;
float Kd = 0.0;
float target_angle = 0.0; // זווית רצויה במעלות (בטווח +-15 מעלות)

// משתנים לחישוב בקרת PID דיסקרטית
float error = 0.0;
float prev_error = 0.0;
float integral = 0.0;
float derivative = 0.0;
float pid_output = 0.0;

unsigned long prev_time = 0;
const unsigned long sample_time_ms = 20; // זמן דגימה: 20 מילישניות (50Hz)

// פונקציית עזר להמרת פולסים של אנקודר למעלות
float tick_to_deg(long tick) {
  return tick * 360.0 / PULSES_PER_REV;
}

void setup() {
  Serial.begin(9600);
  Serial.setTimeout(50); // מניעת השהייה של שנייה שלמה בקליטת פרמטרים
  
  // הגדרת פיני המנוע כיציאות
  pinMode(enA, OUTPUT);
  pinMode(MOTOR_CW, OUTPUT);
  pinMode(MOTOR_CCW, OUTPUT);
  
  // עצירת המנוע בתחילת הריצה
  digitalWrite(MOTOR_CW, LOW);
  digitalWrite(MOTOR_CCW, LOW);
  analogWrite(enA, 0);
  
  prev_time = millis();
  
  // תפריט הנחיות למשתמש ב-Serial Monitor
  Serial.println("=== Inverted Pendulum PID Controller ===");
  Serial.println("1. Hold pendulum upright (0 deg) and press Arduino RESET button.");
  Serial.println("2. Enter: Kp Ki Kd TargetAngle (e.g., 6.2 0 0.15 3)");
  Serial.println("Time(ms)\tTarget(deg)\tCurrent(deg)\tPWM");
}

void loop() {
  // 1. קליטת פרמטרים וזווית יעד מהמשתמש בזמן אמת
  if (Serial.available() > 0) {
    readUserInput();
  }

  // 2. לולאת בקרה במרווחי זמן קבועים (dt)
  unsigned long current_time = millis();
  if (current_time - prev_time >= sample_time_ms) {
    float dt = (current_time - prev_time) / 1000.0; // המרה לשניות
    prev_time = current_time;

    // קריאת מיקום האנקודר והמרה לזווית במעלות
    encoder_count = myEnc.read();
    current_angle = tick_to_deg(encoder_count);

    // עצירת בטיחות אם המטוטלת נופלת מעבר ל-55 מעלות
    if (abs(current_angle) > 55.0) {
      driveMotor(0);
      integral = 0.0;
      prev_error = 0.0;
      return;
    }

    // חישוב אות השגיאה: e(t) = r(t) - y(t)
    error = target_angle - current_angle;

    // חישוב הרכיב האינטגרלי (עם הגבלת Anti-Windup למניעת רוויה)
    integral += error * dt;
    integral = constrain(integral, -100.0, 100.0);

    // חישוב הרכיב הדיפרנציאלי (נגזרת השגיאה)
    derivative = (error - prev_error) / dt;

    // חישוב אות הבקרה הכולל
    pid_output = (Kp * error) + (Ki * integral) + (Kd * derivative);

    // שליחת הפקודה למנוע
    driveMotor(pid_output);

    // שמירת השגיאה הנוכחית לצעד הבא
    prev_error = error;

    // 3. הדפסת נתונים למסך לצורך תיעוד ושרטוט גרפים בדו"ח
    Serial.print(current_time);
    Serial.print("\t");
    Serial.print(target_angle);
    Serial.print("\t");
    Serial.print(current_angle, 2);
    Serial.print("\t");
    Serial.println(constrain((int)pid_output, -255, 255));
  }
}

// פונקציה לשליטה בכיוון הסיבוב ובמהירות המנוע (PWM)
void driveMotor(float control_signal) {
  int pwm_val = constrain((int)abs(control_signal), 0, 255);

  if (control_signal > 0) {
    // סיבוב עם כיוון השעון
    digitalWrite(MOTOR_CW, HIGH);
    digitalWrite(MOTOR_CCW, LOW);
  } else if (control_signal < 0) {
    // סיבוב נגד כיוון השעון
    digitalWrite(MOTOR_CW, LOW);
    digitalWrite(MOTOR_CCW, HIGH);
  } else {
    // עצירת מנוע
    digitalWrite(MOTOR_CW, LOW);
    digitalWrite(MOTOR_CCW, LOW);
  }

  analogWrite(enA, pwm_val);
}

// פונקציה לקליטת ערכי PID וזווית יעד מהמשתמש
void readUserInput() {
  float new_Kp = Serial.parseFloat();
  float new_Ki = Serial.parseFloat();
  float new_Kd = Serial.parseFloat();
  float new_target = Serial.parseFloat();

  // ניקוי שאריות מהבאפר (כמו תו Enter)
  while (Serial.available() > 0) {
    Serial.read();
  }

  // בדיקה שזווית היעד נמצאת בתחום המותר (+-15 מעלות)
  if (new_target >= -15.0 && new_target <= 15.0) {
    Kp = new_Kp;
    Ki = new_Ki;
    Kd = new_Kd;
    target_angle = new_target;
    
    // איפוס האינטגרל והשגיאה הקודמת בכל עדכון פרמטרים
    integral = 0.0;
    prev_error = 0.0;
    
    Serial.print("Updated -> Kp: "); Serial.print(Kp);
    Serial.print(" | Ki: "); Serial.print(Ki);
    Serial.print(" | Kd: "); Serial.print(Kd);
    Serial.print(" | Target: "); Serial.println(target_angle);
  } else {
    Serial.println("Error: Target angle must be between -15 and +15 degrees.");
  }
}
