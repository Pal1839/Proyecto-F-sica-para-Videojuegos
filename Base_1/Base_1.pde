/****************************************************************************** //<>// //<>//
* GRADO EN DISEÑO Y DESARROLLO DE VIDEOJUEGOS – FÍSICA PARA VIDEOJUEGOS
* Proyecto Final de la asignatura
* Curso académico: 2026/2027
********************** Estudiante 1 ******************************************
* Nombre y apellidos: Eva de la Paz Florido
* DNI: 51016066L
********************** Estudiante 2 ******************************************
* Nombre y apellidos: Paloma García Navas
* DNI: 50377091F
******************************************************************************
* Resumen: Explicar aquí brevemente en qué consiste la animación.
*****************************************************************************/


//Spring endings
PVector[] ma, mb;   // Spring endings in global reference system   
PVector[] mblocal;  // Position of mb spring endings in the local reference system of the box 

//Orientation and velocity of the cannon


//Box settings
float a = 25.0;        // Altura del rectángulo
float b = a*8;          // Ancho del rectángulo 
float boxMass  = 1.0;    // Total mass of the box
float boxInertia = 1/12.0 * boxMass * (a*a + b*b);  // Inertia for a square shape 

//Cannon and bullet
int cannonX = 0;                 // X position of the cannon
int cannonY = 0;
PVector bulletPos, bulletPosNew;   // Position of the bullet in times t-1 (bulletPos) and t (bulletPosNew)
int bulletVel = -1200;             // Current velocity of the bullet
float bulletMass = 0.06;           // Mass of the bullet
float restitution = 0.5;           // Coefficient of restitution to compute the impulse 
float cannonTheta = 0;               // angle of the cannon, in radians
float cannonDeltaTheta = PI / 100.0; // change of angle per step
int cannonDeltaV = 10;                 // change of velocity per step

//Box kinematics
PVector boxPos, boxVel;            // Position and velocity of the center of mass of the box
float boxRot, boxOmega;            // Rotation and angular velocity of the box

//Spring settings
float l0 = 210;                   // Rest length of springs
float k = 1;                      // Stiffness of springs

//Simulation settings
int fps = 60;                      // Refresh rate
int substeps = 5;                  // Number of substeps per rendering frame
float h = 1.0 / (fps * substeps);  // Time step of the animation
boolean fire = false;              // If true, the bullet is being fired
boolean pause = false;             // If true, the animation and the bullet are paused

/////////////////////////////////////////
// Function for the computation of spring force
// inputs: Positions of the end points of the spring, rest length, and stiffness
// outputs: Force on end point 'a'
/////////////////////////////////////////

PVector SpringForce(PVector a, PVector b, float L0, float k)
{
  return PVector.mult(PVector.sub(a, b), k * (L0 / PVector.dist(a, b) - 1));
}

/////////////////////////////////////////
// Function for the computation of a ray-segment intersection test
// inputs: The ray is defined by the positions a0 (t=0) and a1 (t=1).
// The segment is defined by the positions b and c,
// with the outward normal obtained by rotating c-b 90deg around the z axis.
// outputs: If there is no collision, the method returns -1.0
// If there is a collision, the method returns the collision time
// and writes the collision position and outward normal
/////////////////////////////////////////

float CollisionTest(PVector a0, PVector a1, PVector b, PVector c, PVector p, PVector N)
{
  float t = -1.0;
  
  PVector da = PVector.sub(a1, a0);
  float den = c.x * da.y - c.y * da.x + da.x * b.y - da.y * b.x;
  float num = c.x * b.y - b.x * c.y + c.y * a0.x - c.x * a0.y + a0.y * b.x - a0.x * b.y;
  if (den == 0)
  {
    return -1.0;
  }
  
  t = num / den;
  if (t < 0.0 || t > 1.0)
  {
    return -1.0;
  }
  
  p.set(PVector.add(a0, PVector.mult(da, t)));
  
  float pdot = PVector.dot(PVector.sub(c, b), PVector.sub(p, b));
  if (pdot < 0.0 || pdot > (PVector.sub(c, b)).magSq())
  {
    return -1.0;
  }
  
  N.set(PVector.sub(c, b)); //<>//
  N.normalize(); //<>//
  N.rotate(PI/2.0);
  
  return t;
}

/////////////////////////////////////////
// Function for the computation of an impulse between particle 'a' and rigid body 'b'.
// inputs: 'normal' pointing from body 'b' toward particle 'a', velocity 'va' of the particle,
// position 'posb' of the collision relative to the center of mass of 'b',
// linear velocity 'vb' and angular velocity 'wb' of body 'b',
// mass 'ma' of the particle, mass 'mb' of the body, inertia 'inertiab' of the body,
// coefficient of restitution 'rest'.
// outputs: The impulse on particle 'a'.
/////////////////////////////////////////

float CollisionImpulse(PVector normal, PVector va, PVector posb, PVector vb, float wb, float ma, float mb, float inertiab, float rest)
{
  PVector wbvec = new PVector(0.0, 0.0, wb);
  
  PVector vrel0 = PVector.sub(va, PVector.add(vb, wbvec.cross(posb)));
  PVector sa = PVector.mult(normal, 1.0/ma);
  PVector sb = PVector.add(PVector.mult(normal, 1.0/mb), PVector.mult((posb.cross(normal)).cross(posb), 1.0/inertiab));
  
  return - (1.0 + rest) * PVector.dot(normal, vrel0) / PVector.dot(normal, PVector.add(sa, sb));
}

void setup()
{
  size(480, 810);
  frameRate(fps);

  //Initialize box
  boxPos = new PVector(width/2, height/2);
  boxRot = 0;
  boxVel = new PVector(0.0, 0.0);
  boxOmega = 0;
  
  //Initialize bullet
  bulletPos = new PVector(0.0, 0.0);
  bulletPosNew = new PVector(0.0, 0.0);

  //Initialize springs
  ma = new PVector[2];
  ma[0] = new PVector(0, height/2.0);
  ma[1] = new PVector(width, height/2.0);
  
  mblocal = new PVector[2];
  mblocal[0] = new PVector(-b / 2.0, 0);
  mblocal[1] = new PVector(b / 2.0, 0);

  mb = new PVector[2];
  for (int i = 0; i < 2; i++)
  {
    mb[i] = new PVector(0, 0);
    mb[i].set(mblocal[i]);
    mb[i].rotate(boxRot);
    mb[i].add(boxPos);
  }
}

void draw()
{
  //Update cannon
    if (keyPressed)
  {
    if (key == CODED)
    {
      if (keyCode == UP)
      {
        cannonTheta = cannonTheta + cannonDeltaTheta;
        if (cannonTheta > PI)
        {
          cannonTheta = PI;
        }
      }
      else if (keyCode == DOWN)
      {
        cannonTheta = cannonTheta - cannonDeltaTheta;
        if (cannonTheta < 0)
        {
          cannonTheta = 0;
        }
      }
    }
  }
  
  //Update bullet
  if (keyPressed && (pause || !fire))
  {
    if (key == ENTER || key == RETURN)
    {
      fire = true;
      pause = false;
      bulletPosNew.set(cannonX, height);
    }
  }
  if (fire && !pause)
  {
    bulletPos.set(bulletPosNew);
    bulletPosNew.y = bulletPosNew.y + h * substeps * bulletVel;
    if(bulletPosNew.y < 0)
    {
      fire = false;
    }
  }
      
  ///////////////////////////////////////////////////
  // COLLISION-FREE DYNAMICS
  ///////////////////////////////////////////////////
  
  for (int step = 0; step < substeps && !pause; step++)
  {
    //Initialize force and torque
    PVector force = new PVector(0, boxMass * 9.8);
    float torque = 0;
    
    //Accumulate spring forces
    for (int i=0; i<2; i++)
    {
      PVector springForce = SpringForce(mb[i], ma[i], l0, k);
      force.add(springForce);
      torque += ((PVector.sub(mb[i], boxPos)).cross(springForce)).z;
    }
    
    //Integrate velocities
    boxVel.add(PVector.mult(force, h / boxMass));
    boxOmega += h / boxInertia * torque;
  
    //Integrate positions
    boxPos.add(PVector.mult(boxVel, h));
    boxRot += h * boxOmega;
  
    //Recompute spring end points
    for (int i = 0; i < 2; i++)
    {
      mb[i].set(mblocal[i]);
      mb[i].rotate(boxRot);
      mb[i].add(boxPos);
    }
  }
  
  ///////////////////////////////////////////////////
  // COLLISION HANDLING
  ///////////////////////////////////////////////////
  
  if (fire)
  {
    // COLLISION DETECTION
    
    // Initialize contact variables (collision flag, time, position, normal)
    boolean collision = false;
    float colTime = 10.0; 
    PVector colPos = new PVector();
    PVector colNormal = new PVector();
    
    // Loop through all sides of the cube and execute ray-segment intersections
    for (int i=0; i<2; i++)
    {
      PVector thisPos = new PVector();
      PVector thisNormal = new PVector();

      float thisTime = CollisionTest(bulletPos, bulletPosNew, mb[(i+1)%4], mb[i], thisPos, thisNormal);
      if (thisTime != -1.0 && thisTime < colTime)
      {
        collision = true;
        colTime = thisTime;
        colPos.set(thisPos);
        colNormal.set(thisNormal);
      }
      
    }
    //Collision with a triangle
    

    // COLLISION RESPONSE
    if (collision)
    {
      fire = false;
      
      //Apply collision impulse
      float lambda = CollisionImpulse(colNormal, new PVector(0, bulletVel), PVector.sub(colPos, boxPos), boxVel, boxOmega, bulletMass, boxMass, boxInertia, restitution);
      PVector impulse = PVector.mult(colNormal, -lambda);
      boxVel.add(PVector.mult(impulse, 1.0 / boxMass));
      boxOmega += ((PVector.sub(colPos, boxPos)).cross(impulse)).z / boxInertia;
    }
  }
  


  ///////////////////////////////////////////////////
  // RENDERING
  ///////////////////////////////////////////////////

  background(143, 234, 255);

  //Draw cannon
  fill(72, 84, 102);
  pushMatrix();
  translate(cannonX,cannonY);
  rotate(cannonTheta);
  rectMode(CORNER);
  rect(cannonX+240, cannonY, 40, 20);
  popMatrix();
  
  

  //Draw box
  fill(0, 0, 255);
  pushMatrix();
  translate(boxPos.x, boxPos.y);
  rotate(boxRot);
  rectMode(CENTER);
  rect(0, 0, b, a);
  popMatrix();
  
  //Draw triangles
  fill(200,0,55);
  triangle(0,150,0,270,200,270);
  fill(200,0,55);
  triangle(480,150,480,270,280,270);
  
  //Draw springs
  stroke(0);
  for (int i = 0; i < 2; i++)
  {
    line(ma[i].x, ma[i].y, mb[i].x, mb[i].y);
  }
  
  //Draw bullet
  if (fire)
  {
    fill(255);
    ellipse(bulletPosNew.x, bulletPosNew.y, 10, 10);
  }
  
}
