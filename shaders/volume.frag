// volume.frag - draws the 3D fluid by RAY MARCHING.
//
// This runs once for every pixel. For each pixel:
//   1. Make the ray: start at the eye, go through this pixel.
//   2. Find where the ray enters and leaves the box (0..1 on each axis).
//   3. Walk from the entry to the exit in small steps. At each step,
//      read the 3D texture (fluid amount and temperature) and add what
//      is there to the pixel, front to back:
//         color        += what this step adds * how much light still gets through
//         transmission *= how much this step lets through
//      Once almost nothing gets through anymore, stop early.
//   4. Whatever light still gets through shows the background (floor
//      or sky) - or a ball (heater, cooler, obstacle) if the ray hits one.
#version 330 core

in vec2 texCoord;   // 0..1 across the view
out vec4 fragColor;

uniform sampler3D volume;   // r = fluid amount (0..1), g = temperature (scaled 0..1)

// Camera
uniform vec3 eye;
uniform vec3 camForward, camRight, camUp;
uniform float tanHalfFov;
uniform float pixelAngle;   // width of one pixel, per unit of distance from the eye

// Grid
uniform vec3 texScale, texOffset;   // world (box 0..1) -> texture coordinates
uniform float stepSize;             // world units per ray step
uniform float cellSize;             // world size of one cell
uniform int maxSteps;

// Fluid look
uniform vec3 fluidColor;
uniform int isGas;
uniform float liquidOpacity;
uniform float surfaceAlpha;
uniform float roomTemperature;
uniform float tempMin, tempRange;

// Balls (heaters, coolers, obstacles): xyz = center, w = radius
uniform int ballCount;
uniform vec4 balls[16];
uniform vec4 ballColors[16];   // rgb = color, a = glow

// Mouse preview
uniform int hoverMode;     // 0 none, 1 ring on the floor, 2 ring around a point
uniform vec3 hoverPoint;
uniform float hoverRadius;
uniform vec3 hoverColor;

const vec3 LIGHT = normalize(vec3(0.45, 0.85, 0.30));   // direction toward the light
const vec3 HOT   = vec3(1.0, 0.35, 0.08);
const vec3 COLD  = vec3(0.25, 0.65, 1.0);

// Read the grid at a world position.
vec2 readVolume(vec3 p) {
    return texture(volume, p * texScale + texOffset).rg;
}

// Hot glow / cold glow for a temperature in the texture's 0..1 scale.
vec3 temperatureGlow(float t01, out float strength) {
    float temperature = tempMin + t01 * tempRange;
    float hot  = clamp((temperature - roomTemperature) / 70.0, 0.0, 1.0);
    float cold = clamp((roomTemperature - temperature) / 15.0, 0.0, 1.0);
    strength = hot + cold;
    return hot * HOT + cold * COLD;
}

vec3 sky(vec3 dir) {
    float t = clamp(dir.y * 0.5 + 0.5, 0.0, 1.0);
    return mix(vec3(0.045, 0.05, 0.065), vec3(0.12, 0.14, 0.19), t);
}

// Thin lines every 'spacing' units on a plane (1 on a line, 0 between).
float gridLines(vec2 p, float spacing, float width) {
    vec2 d = abs(fract(p / spacing + 0.5) - 0.5) * spacing;
    return 1.0 - smoothstep(0.0, width, min(d.x, d.y));
}

// What is behind everything: the floor (y = 0) or the sky.
vec3 background(vec3 dir) {
    if (dir.y > -0.0001) return sky(dir);
    float t = -eye.y / dir.y;
    vec3 p = eye + dir * t;
    float lineWidth = 1.2 * pixelAngle * t;

    bool insideBox = p.x > 0.0 && p.x < 1.0 && p.z > 0.0 && p.z < 1.0;
    if (insideBox) {
        // The box's own floor: lighter tiles, and the tool preview ring.
        vec3 color = vec3(0.13, 0.14, 0.17);
        color = mix(color, vec3(0.21, 0.22, 0.27), 0.8 * gridLines(p.xz, 0.125, lineWidth));
        if (hoverMode == 1) {
            float d = length(p.xz - hoverPoint.xz);
            float ring = 1.0 - smoothstep(0.0, 2.0 * lineWidth, abs(d - hoverRadius));
            color = mix(color, hoverColor, max(ring, 0.15 * step(d, hoverRadius)));
        }
        return color;
    }
    // The room's floor: fades into the distance, darker next to the box
    // (a soft shadow, so the box looks like it stands on the floor).
    vec3 color = vec3(0.065, 0.072, 0.09);
    color = mix(color, vec3(0.12, 0.13, 0.16), 0.7 * gridLines(p.xz, 0.25, lineWidth));
    vec2 outside = max(max(-p.xz, p.xz - 1.0), 0.0);
    color *= mix(0.45, 1.0, smoothstep(0.0, 0.2, length(outside)));
    float fade = exp(-0.4 * length(p.xz - 0.5));
    return mix(sky(dir) * 0.9, color, fade);
}

// 1 on the edges of the box (where two faces meet), 0 elsewhere.
float boxEdge(vec3 p, float width) {
    vec3 d = min(p, 1.0 - p);                                     // distance to each pair of faces
    float middle = max(min(d.x, d.y), min(max(d.x, d.y), d.z));   // the middle one of the three
    return 1.0 - smoothstep(0.0, width, middle);
}

// A different fixed "random" number for every pixel, to start each
// ray at a slightly different spot. This turns banding (rings) into
// fine noise, which the eye notices much less.
float pixelNoise() {
    return fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453);
}

void main() {
    // ---- 1. The ray ----
    vec2 ndc = texCoord * 2.0 - 1.0;
    vec3 dir = normalize(camForward + camRight * (ndc.x * tanHalfFov) + camUp * (ndc.y * tanHalfFov));

    // ---- 2. Where it crosses the box (the "slab" method) ----
    // For each axis: at which distance t does the ray cross the two
    // planes of that axis? It is inside the box where it is between
    // the planes of ALL three axes.
    vec3 tPlane0 = (vec3(0.0) - eye) / dir;
    vec3 tPlane1 = (vec3(1.0) - eye) / dir;
    vec3 tEnter3 = min(tPlane0, tPlane1);
    vec3 tLeave3 = max(tPlane0, tPlane1);
    float tEnter = max(max(tEnter3.x, tEnter3.y), max(tEnter3.z, 0.0));
    float tLeave = min(min(tLeave3.x, tLeave3.y), tLeave3.z);

    // Nearest ball the ray hits (ray-sphere intersection).
    float tBall = 1e9;
    int hitBall = -1;
    for (int i = 0; i < ballCount; ++i) {
        vec3 toEye = eye - balls[i].xyz;
        float b = dot(toEye, dir);
        float c = dot(toEye, toEye) - balls[i].w * balls[i].w;
        float h = b * b - c;
        if (h > 0.0) {
            float t = -b - sqrt(h);
            if (t > 0.0 && t < tBall) { tBall = t; hitBall = i; }
        }
    }

    vec3 color = vec3(0.0);
    float transmission = 1.0;   // how much light from further away still gets through

    if (tEnter < tLeave) {
        // About 1.5 pixels wide at any distance (thinner lines break up into dots).
        float edgeWidth = 1.5 * pixelAngle * tEnter;
        // Front edges of the glass box.
        color += 0.35 * boxEdge(eye + dir * tEnter, edgeWidth) * vec3(0.6, 0.65, 0.75);

        // ---- 3. March through the box ----
        float tEnd = min(tLeave, tBall);
        float t = tEnter + pixelNoise() * stepSize;
        bool inLiquid = false;

        for (int i = 0; i < maxSteps; ++i) {
            if (t >= tEnd) break;
            vec3 p = eye + dir * t;
            vec2 cell = readVolume(p);
            float amount = cell.r;
            float glowStrength;
            vec3 glow = temperatureGlow(cell.g, glowStrength);

            if (isGas == 1) {
                // --- Gas: fog. Thicker where there is more of it. ---
                float alpha = 1.0 - exp(-amount * 30.0 * stepSize);
                if (alpha > 0.001) {
                    // Cheap lighting: if there is more gas a little way
                    // toward the light, this spot is in its shadow.
                    float shadowing = readVolume(p + LIGHT * 4.0 * cellSize).r;
                    float light = 0.45 + 0.55 * exp(-3.0 * shadowing);
                    vec3 gasColor = fluidColor * light;
                    gasColor = mix(gasColor, glow, 0.6 * min(glowStrength, 1.0));
                    color += transmission * alpha * gasColor;
                    transmission *= 1.0 - alpha;
                }
            } else {
                // --- Liquid: a surface where it becomes more than half full ---
                if (!inLiquid && amount > 0.5) {
                    // Find the surface more precisely between the last
                    // step (outside) and this one (inside): halve the gap 5 times.
                    float tOut = max(t - stepSize, tEnter), tIn = t;
                    for (int k = 0; k < 5; ++k) {
                        float tMid = 0.5 * (tOut + tIn);
                        if (readVolume(eye + dir * tMid).r > 0.5) tIn = tMid; else tOut = tMid;
                    }
                    vec3 s = eye + dir * tIn;

                    // Surface direction ("normal"): fluid amount drops
                    // fastest straight out of the liquid. Where the ray
                    // entered the liquid right at the glass, use the glass.
                    vec3 normal;
                    if (tIn - tEnter < 1.5 * stepSize) {
                        if (tEnter == tEnter3.x)      normal = vec3(-sign(dir.x), 0.0, 0.0);
                        else if (tEnter == tEnter3.y) normal = vec3(0.0, -sign(dir.y), 0.0);
                        else                          normal = vec3(0.0, 0.0, -sign(dir.z));
                    } else {
                        float h = cellSize;
                        vec3 gradient = vec3(
                            readVolume(s + vec3(h, 0, 0)).r - readVolume(s - vec3(h, 0, 0)).r,
                            readVolume(s + vec3(0, h, 0)).r - readVolume(s - vec3(0, h, 0)).r,
                            readVolume(s + vec3(0, 0, h)).r - readVolume(s - vec3(0, 0, h)).r);
                        normal = -normalize(gradient + vec3(0.0, 1e-5, 0.0));
                    }

                    // Lighting: diffuse (facing the light), a shiny highlight,
                    // and a reflection of the sky that is stronger at grazing
                    // angles (the "Fresnel" effect: a lake looks like a mirror
                    // far away but you see into it straight down).
                    float diffuse = max(dot(normal, LIGHT), 0.0);
                    vec3 halfway = normalize(LIGHT - dir);
                    float shine = pow(max(dot(normal, halfway), 0.0), 60.0);
                    float facing = max(dot(normal, -dir), 0.0);
                    float fresnel = 0.04 + 0.96 * pow(1.0 - facing, 5.0);
                    vec3 surface = fluidColor * (0.3 + 0.7 * diffuse);
                    surface = mix(surface, glow, 0.6 * min(glowStrength, 1.0));
                    surface = mix(surface, sky(reflect(dir, normal)) * 2.0, fresnel);
                    surface += 0.7 * shine;

                    float alpha = mix(surfaceAlpha, 1.0, fresnel);
                    color += transmission * alpha * surface;
                    transmission *= 1.0 - alpha;
                    inLiquid = true;
                } else if (inLiquid && amount < 0.5) {
                    inLiquid = false;
                }
                // Inside the liquid, light is absorbed (Beer-Lambert law):
                // the deeper you look, the darker and more colored it gets.
                if (inLiquid) {
                    float alpha = 1.0 - exp(-liquidOpacity * stepSize);
                    vec3 inside = fluidColor * 0.45;
                    inside = mix(inside, glow, 0.7 * min(glowStrength, 1.0));
                    color += transmission * alpha * inside;
                    transmission *= 1.0 - alpha;
                }
            }

            // Hot or cold AIR glows faintly too, so you can see heat rise.
            float heatAlpha = min(glowStrength, 1.0) * (1.0 - amount) * 10.0 * stepSize;
            color += transmission * heatAlpha * glow;

            if (transmission < 0.02) break;   // nothing behind can be seen anymore
            t += stepSize;
        }

        // Back edges of the glass box (seen through the fluid).
        if (tLeave < tBall) {
            color += transmission * 0.25 * boxEdge(eye + dir * tLeave, 1.5 * pixelAngle * tLeave) * vec3(0.6, 0.65, 0.75);
        }
    }

    // ---- 4. Ball or background behind ----
    if (hitBall >= 0) {
        vec3 hit = eye + dir * tBall;
        vec3 normal = normalize(hit - balls[hitBall].xyz);
        vec3 base = ballColors[hitBall].rgb;
        float glowAmount = ballColors[hitBall].a;
        float diffuse = max(dot(normal, LIGHT), 0.0);
        float rim = pow(1.0 - max(dot(normal, -dir), 0.0), 2.0);
        vec3 shaded = base * (0.25 + 0.75 * diffuse);
        // Glowing balls (heaters/coolers) light themselves up.
        shaded = mix(shaded, base * (0.8 + 0.6 * rim), glowAmount);
        shaded += 0.25 * pow(max(dot(reflect(-LIGHT, normal), -dir), 0.0), 30.0);
        color += transmission * shaded;
    } else {
        color += transmission * background(dir);
    }

    // Preview ring around a point (pour / stir tools).
    if (hoverMode == 2) {
        vec3 toPoint = hoverPoint - eye;
        float along = dot(toPoint, dir);
        float distanceToRay = length(toPoint - dir * along);
        float ring = 1.0 - smoothstep(0.0, 2.0 * pixelAngle * along, abs(distanceToRay - hoverRadius));
        color = mix(color, hoverColor, 0.8 * ring);
    }

    fragColor = vec4(color, 1.0);
}
