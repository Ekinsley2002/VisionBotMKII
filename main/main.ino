// Welcome to my quadrupled MKII's controller program
// There is (hopefully) an attatched read me with doumentation of how this works!
// Furthermore, all of my coding sessions are logged in a text document as well. Enjoy!

#include "mainHelper.h"
#include "MotorPositions.h"

void setup() {

  // begin serial reading
  Serial.begin(115200);
  IrReceiver.begin(IR_PIN, ENABLE_LED_FEEDBACK);

  // attatch each servo to the pins and set initial positions without movement
  for( int i = 0; i < 8; i++ ) {

        servos[ i ].attach( servoPins[ i ] );
        servos[ i ].write( initialHomePositions[ i ] );
  }
}

// main loop of the robot
void loop() {
  
  if( !IrReceiver.decode() ) {
    return;
  }

  // decode the data of the IR remote
  auto &d = IrReceiver.decodedIRData;

  // determine if 0 (home) or 1 (gallop)
  switch( d.command ) {

    case 0x16: // 0

      moveRobot( servos, initialHomePositions );
      break;

    case 0x0c: // 1
      homePosition( servos );
      break;
    
    case 0x18: // 2
      gallopingGait( servos );
      break;

    case 0x5e: // 3
      alternatingGallopGait( servos );
      break;
  }

  IrReceiver.resume();
}

void gallopingGait( Servo (&servos)[8] ) {

  // continues walk cycle until home position
  while( 1 ) {

    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    // phase 1
    moveRobot( servos, gallopPhase1 );
    delay(12);

    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    // phase 2
    moveRobot( servos, gallopPhase2 );
    delay(12);

    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    // phase 3
    moveRobot( servos, gallopPhase3 );
    delay(12);

    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    // phase 4
    moveRobot( servos, homePositions );
    delay(100);

    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    // phase 5
    moveRobot( servos, gallopPhase4 );
    delay(12);

    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    // phase 6
    moveRobot( servos, gallopPhase5 );
    delay(12);

    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    // phase 7
    moveRobot( servos, gallopPhase6 );
    delay(12);
    
    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    // phase 8
    moveRobot( servos, homePositions );
    delay(100);
  }
}

void alternatingGallopGait( Servo (&servos)[8] ) {

  homePosition( servos );

  while( 1 ) {
    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    moveRobot( servos, AlternatingGallopPhase1 );
    delay(250);

    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    //homePosition( servos ); // May not need this
    //delay(100);

    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    moveRobot( servos, AlternatingGallopPhase2 );
    delay(250);

    if( checkHomePosition() ) {
      homePosition( servos );
      return;
    }

    //homePosition( servos ); // May not need this
    //delay(100);
  }
}

// Function name: homePosition
// Input: all the servos for the legs      U   L  U   L    U   L  U   L
// Output: Movement to the home position (180, 0, 0, 180, 180, 0, 0, 180)
// Process: Moves the robot to home position
void homePosition( Servo ( &servos )[ 8 ] ) {

  moveRobot( servos, homePositions );
   
}

bool checkHomePosition() {
  auto &d = IrReceiver.decodedIRData;

  if( IrReceiver.decode() ) {

    uint8_t cmd = IrReceiver.decodedIRData.command;

    IrReceiver.resume();

    if (cmd == 0x16) {

      return true;
    }
  }
  return false;
}

// Function name: MoveRobot
// Input: - Array in the following order with a upper and lower for each: FL, FR, BL, BR
// Output: Modularized movement, potential to setup LED output
// Process: One loop to set positions, then move all motors incrementally with 5ms delays
void moveRobot( Servo ( &servos )[ 8 ], int destinationPositions[] ) {

  // Get current positions of all servos
  int currentPositions[8];
  for( int i = 0; i < 8; i++ ) {
    currentPositions[i] = servos[i].read();
  }

  // Calculate the maximum distance any servo needs to travel
  int maxDistance = 0;
  for( int i = 0; i < 8; i++ ) {
    int distance = abs(destinationPositions[i] - currentPositions[i]);
    if( distance > maxDistance ) {
      maxDistance = distance;
    }
  }

  // Move all servos incrementally with small delays
  for( int step = 0; step <= maxDistance; step++ ) {
    for( int i = 0; i < 8; i++ ) {
      int currentPos = currentPositions[i];
      int targetPos = destinationPositions[i];
      
      if( currentPos < targetPos ) {
        servos[i].write(currentPos + 1);
        currentPositions[i]++;
      } else if( currentPos > targetPos ) {
        servos[i].write(currentPos - 1);
        currentPositions[i]--;
      }
    }
    delay(5); // Small delay for smooth movement
  }
}
