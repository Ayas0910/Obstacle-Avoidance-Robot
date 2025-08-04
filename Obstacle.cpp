#include <AFMotor.h>
#include <NewPing.h>
#include <Servo.h>

// Define pins and constants
#define TRIG_PIN A0
#define ECHO_PIN A1
#define MAX_DISTANCE 200
#define STRAIGHT_SPEED 70   // Minimum speed for going straight
#define SLOW_SPEED 50        // Speed when near obstacles (slightly slower than straight)
#define FAST_SPEED 60      // Speed when path is clear (optional)
#define TURN_SPEED 200       // Increased turn speed for faster turning
#define TURN_TIME 300      // Reduced time for turning (milliseconds)
#define OBSTACLE_DISTANCE 50// Detection distance (cm)
#define WARNING_DISTANCE 65  // Distance to start slowing down (cm)

// Setup components
NewPing sonar(TRIG_PIN, ECHO_PIN, MAX_DISTANCE);
AF_DCMotor motor1(1, MOTOR12_1KHZ);
AF_DCMotor motor2(2, MOTOR12_1KHZ);
AF_DCMotor motor3(3, MOTOR34_1KHZ);
AF_DCMotor motor4(4, MOTOR34_1KHZ);
Servo myservo;

int distance = 100;
unsigned long lastObstacleTime = 0;

void setup() {
  Serial.begin(9600);  // Initialize serial communication for debugging
  
  // Initialize servo
  myservo.attach(10);
  myservo.write(115);  // Center position
  delay(1000);
  
  // Set initial speed for all motors
  motor1.setSpeed(STRAIGHT_SPEED);
  motor2.setSpeed(STRAIGHT_SPEED);
  motor3.setSpeed(STRAIGHT_SPEED);
  motor4.setSpeed(STRAIGHT_SPEED);
  
  // Start moving forward immediately
  Serial.println("Starting up - moving forward");
  moveForward();
}

void loop() {
  // Get distance from ultrasonic sensor
  distance = getDistance();
  Serial.print("Distance: ");
  Serial.println(distance);
  
  // Check for obstacles and adjust speed accordingly
  if (distance <= OBSTACLE_DISTANCE) {
    // Record when we detected the obstacle
    lastObstacleTime = millis();
    
    Serial.println("*** OBSTACLE DETECTED ***");
    
    // Stop and back up
    Serial.println("Stopping");
    moveStop();
    delay(200);
    
    Serial.println("Backing up");
    moveBackward();
    delay(500);
    
    Serial.println("Stopping after backup");
    moveStop();
    delay(200);
    
    // Scan surroundings to find clear path
    Serial.println("Scanning for clear path");
    int bestDirection = findClearestPath();
    
    // Turn to the clearest direction
    if (bestDirection == 0) { // Forward is clearest
      Serial.println("Path ahead is clear");
    } else if (bestDirection < 0) { // Left is clearest
      Serial.println("Turning left");
      turnLeft();
    } else { // Right is clearest
      Serial.println("Turning right");
      turnRight();
    }
    
    // Move forward in the new direction
    Serial.println("Moving forward after navigating obstacle");
    moveForward();
  }
  else if (distance <= WARNING_DISTANCE) {
    // Slow down when approaching obstacles
    Serial.println("Obstacle ahead - slowing down");
    moveForwardSlow();
  }
  else {
    // Path is clear, maintain minimum speed for straight movement
    Serial.println("Path clear - moving at minimum speed");
    moveForward();  // Using straight speed (60) as default for straight movement
  }
  
  delay(100);  // Short delay for stability
}

// Find clearest path by scanning around
int findClearestPath() {
  int centerDist, rightDist, leftDist;
  
  // Check center
  myservo.write(115); // Center
  delay(200);  // Reduced delay for faster scanning
  centerDist = getDistance();
  Serial.print("Center distance: ");
  Serial.println(centerDist);
  
  // Check right
  myservo.write(50); // Right
  delay(200);  // Reduced delay for faster scanning
  rightDist = getDistance();
  Serial.print("Right distance: ");
  Serial.println(rightDist);
  
  // Check left
  myservo.write(170); // Left
  delay(200);  // Reduced delay for faster scanning
  leftDist = getDistance();
  Serial.print("Left distance: ");
  Serial.println(leftDist);
  
  // Return to center position
  myservo.write(115);
  
  // Determine best direction (negative for left, positive for right, 0 for center)
  if (centerDist > rightDist && centerDist > leftDist && centerDist > OBSTACLE_DISTANCE) {
    return 0; // Forward is best
  } else if (rightDist > leftDist) {
    return 1; // Right is best
  } else {
    return -1; // Left is best
  }
}

// Get distance from ultrasonic sensor
int getDistance() {
  delay(40);  // Slightly reduced delay for faster readings
  int cm = sonar.ping_cm();
  if (cm == 0) {
    cm = 250;  // If no reading, assume clear path
  }
  return cm;
}

// Stop all motors
void moveStop() {
  motor1.run(RELEASE);
  motor2.run(RELEASE);
  motor3.run(RELEASE);
  motor4.run(RELEASE);
}

// Move forward at minimum cruising speed (60)
void moveForward() {
  motor1.run(FORWARD);
  motor2.run(FORWARD);
  motor3.run(FORWARD);
  motor4.run(FORWARD);
  
  motor1.setSpeed(STRAIGHT_SPEED);
  motor2.setSpeed(STRAIGHT_SPEED);
  motor3.setSpeed(STRAIGHT_SPEED);
  motor4.setSpeed(STRAIGHT_SPEED);
}

// Move forward at slow speed when obstacles are nearby
void moveForwardSlow() {
  motor1.run(FORWARD);
  motor2.run(FORWARD);
  motor3.run(FORWARD);
  motor4.run(FORWARD);
  
  motor1.setSpeed(SLOW_SPEED);
  motor2.setSpeed(SLOW_SPEED);
  motor3.setSpeed(SLOW_SPEED);
  motor4.setSpeed(SLOW_SPEED);
}

// Move forward at fast speed when path is clear (optional function)
void moveForwardFast() {
  motor1.run(FORWARD);
  motor2.run(FORWARD);
  motor3.run(FORWARD);
  motor4.run(FORWARD);
  
  motor1.setSpeed(FAST_SPEED);
  motor2.setSpeed(FAST_SPEED);
  motor3.setSpeed(FAST_SPEED);
  motor4.setSpeed(FAST_SPEED);
}

// Move backward
void moveBackward() {
  motor1.run(BACKWARD);
  motor2.run(BACKWARD);
  motor3.run(BACKWARD);
  motor4.run(BACKWARD);
  
  motor1.setSpeed(SLOW_SPEED);
  motor2.setSpeed(SLOW_SPEED);
  motor3.setSpeed(SLOW_SPEED);
  motor4.setSpeed(SLOW_SPEED);
}

// Turn right with increased speed and reduced time
void turnRight() {
  motor1.run(FORWARD);
  motor2.run(FORWARD);
  motor3.run(BACKWARD);
  motor4.run(BACKWARD);
  
  motor1.setSpeed(TURN_SPEED);
  motor2.setSpeed(TURN_SPEED);
  motor3.setSpeed(TURN_SPEED);
  motor4.setSpeed(TURN_SPEED);
  
  delay(TURN_TIME);
  
  moveStop();
  delay(100);  // Reduced delay after turning
}

// Turn left with increased speed and reduced time
void turnLeft() {
  motor1.run(BACKWARD);
  motor2.run(BACKWARD);
  motor3.run(FORWARD);
  motor4.run(FORWARD);
  
  motor1.setSpeed(TURN_SPEED);
  motor2.setSpeed(TURN_SPEED);
  motor3.setSpeed(TURN_SPEED);
  motor4.setSpeed(TURN_SPEED);
  
  delay(TURN_TIME);
  
  moveStop();
  delay(100);  // Reduced delay after turning
}