// Physics simulation variables
let spheres = [];
let hexagon;
let isRunning = true;
let trailsEnabled = false;

// Simulation parameters
let params = {
    numSpheres: 50,
    sphereSize: 8,
    variableMass: true,
    wallBounce: 0.85,
    sphereBounce: 0.90,
    gravity: 2.0,
    friction: 0.01,
    airResistance: 0.001,
    rotationSpeed: 0.5,
    velocityMultiplier: 2.0,
    borderThickness: 3,
    bgColor: '#1a1a1a'
};

// FPS tracking
let fpsHistory = [];
let lastFrameTime = 0;

// Sphere class
class Sphere {
    constructor(x, y, radius, mass) {
        this.pos = createVector(x, y);
        this.vel = createVector(
            random(-2, 2) * params.velocityMultiplier,
            random(-2, 2) * params.velocityMultiplier
        );
        this.radius = radius;
        this.mass = mass;
        this.color = color(
            random(100, 255),
            random(100, 255),
            random(100, 255)
        );
        this.trail = [];
    }

    update(dt) {
        // Apply gravity in global frame
        let gravityForce = createVector(0, params.gravity * this.mass);
        let acceleration = p5.Vector.div(gravityForce, this.mass);

        // Apply air resistance
        let airResist = this.vel.copy().mult(-params.airResistance * this.mass);
        acceleration.add(p5.Vector.div(airResist, this.mass));

        // Apply friction
        let frictionForce = this.vel.copy().mult(-params.friction);
        acceleration.add(frictionForce);

        this.vel.add(p5.Vector.mult(acceleration, dt));
        this.pos.add(p5.Vector.mult(this.vel, dt));

        // Update trail
        if (trailsEnabled) {
            this.trail.push(this.pos.copy());
            if (this.trail.length > 30) {
                this.trail.shift();
            }
        } else {
            this.trail = [];
        }
    }

    display() {
        // Draw trail
        if (trailsEnabled && this.trail.length > 1) {
            noFill();
            stroke(this.color);
            strokeWeight(1);
            beginShape();
            for (let p of this.trail) {
                vertex(p.x, p.y);
            }
            endShape();
        }

        // Draw sphere
        fill(this.color);
        noStroke();
        circle(this.pos.x, this.pos.y, this.radius * 2);
    }

    checkCollisionWithSphere(other) {
        let dist = p5.Vector.dist(this.pos, other.pos);
        return dist < (this.radius + other.radius);
    }

    resolveCollisionWithSphere(other) {
        // Calculate collision normal
        let normal = p5.Vector.sub(other.pos, this.pos);
        let distance = normal.mag();

        if (distance === 0) return;

        normal.normalize();

        // Relative velocity
        let relVel = p5.Vector.sub(this.vel, other.vel);
        let velAlongNormal = relVel.dot(normal);

        // Don't resolve if spheres are separating
        if (velAlongNormal > 0) return;

        // Calculate impulse
        let restitution = params.sphereBounce;
        let impulseScalar = -(1 + restitution) * velAlongNormal;
        impulseScalar /= (1 / this.mass + 1 / other.mass);

        let impulse = p5.Vector.mult(normal, impulseScalar);

        // Apply impulse
        this.vel.add(p5.Vector.div(impulse, this.mass));
        other.vel.sub(p5.Vector.div(impulse, other.mass));

        // Position correction to prevent overlap
        let overlap = (this.radius + other.radius) - distance;
        let correction = p5.Vector.mult(normal, overlap / 2);
        this.pos.sub(correction);
        other.pos.add(correction);
    }
}

// Hexagon container class
class Hexagon {
    constructor(centerX, centerY, radius) {
        this.center = createVector(centerX, centerY);
        this.radius = radius;
        this.rotation = 0;
        this.vertices = [];
        this.edges = [];
        this.updateVertices();
    }

    updateVertices() {
        this.vertices = [];
        this.edges = [];

        for (let i = 0; i < 6; i++) {
            let angle = this.rotation + (PI / 3) * i;
            let x = this.center.x + cos(angle) * this.radius;
            let y = this.center.y + sin(angle) * this.radius;
            this.vertices.push(createVector(x, y));
        }

        // Create edges
        for (let i = 0; i < 6; i++) {
            let next = (i + 1) % 6;
            this.edges.push({
                start: this.vertices[i],
                end: this.vertices[next],
                normal: this.getEdgeNormal(i)
            });
        }
    }

    getEdgeNormal(edgeIndex) {
        let next = (edgeIndex + 1) % 6;
        let edge = p5.Vector.sub(this.vertices[next], this.vertices[edgeIndex]);
        let normal = createVector(-edge.y, edge.x);
        normal.normalize();
        return normal;
    }

    update(dt) {
        this.rotation += params.rotationSpeed * dt;
        this.updateVertices();
    }

    display() {
        stroke(255);
        strokeWeight(params.borderThickness);
        noFill();

        beginShape();
        for (let v of this.vertices) {
            vertex(v.x, v.y);
        }
        endShape(CLOSE);
    }

    pointInside(point) {
        // Check if point is inside hexagon using cross product method
        let inside = true;
        for (let edge of this.edges) {
            let edgeVec = p5.Vector.sub(edge.end, edge.start);
            let pointVec = p5.Vector.sub(point, edge.start);
            let cross = edgeVec.x * pointVec.y - edgeVec.y * pointVec.x;
            if (cross < 0) {
                inside = false;
                break;
            }
        }
        return inside;
    }

    checkCollisionWithSphere(sphere) {
        for (let i = 0; i < this.edges.length; i++) {
            let edge = this.edges[i];
            let edgeVec = p5.Vector.sub(edge.end, edge.start);
            let sphereVec = p5.Vector.sub(sphere.pos, edge.start);

            // Project sphere position onto edge
            let edgeLength = edgeVec.mag();
            edgeVec.normalize();
            let projection = sphereVec.dot(edgeVec);
            projection = constrain(projection, 0, edgeLength);

            // Find closest point on edge
            let closest = p5.Vector.add(
                edge.start,
                p5.Vector.mult(edgeVec, projection)
            );

            // Check distance
            let distance = p5.Vector.dist(sphere.pos, closest);

            if (distance < sphere.radius) {
                // Collision detected
                let normal = p5.Vector.sub(sphere.pos, closest);
                normal.normalize();

                // Calculate relative velocity considering rotation
                let edgeCenter = p5.Vector.add(edge.start, edge.end).div(2);
                let radiusVec = p5.Vector.sub(edgeCenter, this.center);
                let tangentialVel = createVector(-radiusVec.y, radiusVec.x);
                tangentialVel.mult(params.rotationSpeed);

                let relativeVel = p5.Vector.sub(sphere.vel, tangentialVel);
                let velAlongNormal = relativeVel.dot(normal);

                // Only resolve if moving towards wall
                if (velAlongNormal < 0) {
                    // Reflect velocity
                    let impulse = -velAlongNormal * (1 + params.wallBounce);
                    let deltaV = p5.Vector.mult(normal, impulse);
                    sphere.vel.add(deltaV);

                    // Add tangential velocity transfer from rotation
                    let tangentialTransfer = p5.Vector.mult(tangentialVel, 0.3);
                    sphere.vel.add(tangentialTransfer);

                    // Position correction
                    let overlap = sphere.radius - distance;
                    sphere.pos.add(p5.Vector.mult(normal, overlap));
                }
            }
        }
    }
}

function setup() {
    let canvasContainer = document.getElementById('canvas-container');
    let canvasWidth = canvasContainer.clientWidth;
    let canvasHeight = canvasContainer.clientHeight;

    let canvas = createCanvas(canvasWidth, canvasHeight);
    canvas.parent('canvas-container');

    // Initialize hexagon
    let hexRadius = min(width, height) * 0.35;
    hexagon = new Hexagon(width / 2, height / 2, hexRadius);

    // Initialize spheres
    initializeSpheres();

    // Setup UI controls
    setupControls();

    frameRate(60);
}

function draw() {
    // Update FPS
    updateFPS();

    // Clear background
    if (!trailsEnabled) {
        background(params.bgColor);
    } else {
        fill(params.bgColor + '20');
        noStroke();
        rect(0, 0, width, height);
    }

    if (isRunning) {
        let dt = min(deltaTime / 1000, 0.033); // Cap dt to prevent instability

        // Update hexagon rotation
        hexagon.update(dt);

        // Update spheres
        for (let sphere of spheres) {
            sphere.update(dt);
            hexagon.checkCollisionWithSphere(sphere);
        }

        // Check sphere-sphere collisions
        for (let i = 0; i < spheres.length; i++) {
            for (let j = i + 1; j < spheres.length; j++) {
                if (spheres[i].checkCollisionWithSphere(spheres[j])) {
                    spheres[i].resolveCollisionWithSphere(spheres[j]);
                }
            }
        }
    }

    // Display hexagon
    hexagon.display();

    // Display spheres
    for (let sphere of spheres) {
        sphere.display();
    }
}

function initializeSpheres() {
    spheres = [];
    let hexRadius = hexagon.radius * 0.8;

    for (let i = 0; i < params.numSpheres; i++) {
        let angle = random(TWO_PI);
        let r = random(hexRadius * 0.5);
        let x = hexagon.center.x + cos(angle) * r;
        let y = hexagon.center.y + sin(angle) * r;

        let mass = params.variableMass ? random(0.5, 2.0) : 1.0;
        let radius = params.sphereSize * (params.variableMass ? sqrt(mass) : 1);

        spheres.push(new Sphere(x, y, radius, mass));
    }
}

function setupControls() {
    // Number of spheres
    setupSlider('numSpheres', (val) => {
        params.numSpheres = val;
        initializeSpheres();
    });

    // Sphere size
    setupSlider('sphereSize', (val) => {
        params.sphereSize = val;
        for (let sphere of spheres) {
            let baseMass = params.variableMass ? sphere.mass : 1.0;
            sphere.radius = val * (params.variableMass ? sqrt(baseMass) : 1);
        }
    });

    // Variable mass toggle
    document.getElementById('variableMass').addEventListener('change', (e) => {
        params.variableMass = e.target.checked;
        initializeSpheres();
    });

    // Wall bounciness
    setupSlider('wallBounce', (val) => params.wallBounce = val);

    // Sphere bounciness
    setupSlider('sphereBounce', (val) => params.sphereBounce = val);

    // Gravity
    setupSlider('gravity', (val) => params.gravity = val);

    // Friction
    setupSlider('friction', (val) => params.friction = val);

    // Air resistance
    setupSlider('airResistance', (val) => params.airResistance = val);

    // Rotation speed
    setupSlider('rotationSpeed', (val) => params.rotationSpeed = val);

    // Velocity multiplier
    setupSlider('velocityMultiplier', (val) => params.velocityMultiplier = val);

    // Enable trails
    document.getElementById('enableTrails').addEventListener('change', (e) => {
        trailsEnabled = e.target.checked;
    });

    // Border thickness
    setupSlider('borderThickness', (val) => params.borderThickness = val);

    // Background color
    document.getElementById('bgColor').addEventListener('input', (e) => {
        params.bgColor = e.target.value;
    });

    // Start/Pause button
    document.getElementById('startPauseBtn').addEventListener('click', () => {
        isRunning = !isRunning;
        document.getElementById('startPauseBtn').textContent = isRunning ? 'Pause' : 'Start';
    });

    // Reset button
    document.getElementById('resetBtn').addEventListener('click', () => {
        hexagon.rotation = 0;
        initializeSpheres();
    });
}

function setupSlider(id, callback) {
    let slider = document.getElementById(id);
    let valueDisplay = document.getElementById(id + 'Value');

    slider.addEventListener('input', (e) => {
        let value = parseFloat(e.target.value);
        valueDisplay.textContent = value.toFixed(id === 'numSpheres' ||
                                                  id === 'sphereSize' ||
                                                  id === 'borderThickness' ? 0 :
                                                  id === 'airResistance' ? 3 : 2);
        callback(value);
    });
}

function updateFPS() {
    let currentTime = millis();
    if (lastFrameTime !== 0) {
        let fps = 1000 / (currentTime - lastFrameTime);
        fpsHistory.push(fps);
        if (fpsHistory.length > 10) {
            fpsHistory.shift();
        }
        let avgFps = fpsHistory.reduce((a, b) => a + b, 0) / fpsHistory.length;
        document.getElementById('fps').textContent = Math.round(avgFps);
    }
    lastFrameTime = currentTime;
}

function windowResized() {
    let canvasContainer = document.getElementById('canvas-container');
    let canvasWidth = canvasContainer.clientWidth;
    let canvasHeight = canvasContainer.clientHeight;

    resizeCanvas(canvasWidth, canvasHeight);

    // Recenter and resize hexagon
    let hexRadius = min(width, height) * 0.35;
    hexagon.center = createVector(width / 2, height / 2);
    hexagon.radius = hexRadius;
    hexagon.updateVertices();

    // Reposition spheres to be within new bounds
    for (let sphere of spheres) {
        sphere.pos.x = map(sphere.pos.x, 0, canvasContainer.clientWidth, 0, width);
        sphere.pos.y = map(sphere.pos.y, 0, canvasContainer.clientHeight, 0, height);

        // Ensure sphere is within hexagon
        if (!hexagon.pointInside(sphere.pos)) {
            let angle = random(TWO_PI);
            let r = random(hexRadius * 0.5);
            sphere.pos.x = hexagon.center.x + cos(angle) * r;
            sphere.pos.y = hexagon.center.y + sin(angle) * r;
        }
    }
}
