const ROSBRIDGE_URL = `${window.location.protocol === "https:" ? "wss" : "ws"}://${window.location.hostname}:9090`;

const canvas = document.getElementById("point-cloud-canvas");
const viewerPlaceholder = document.getElementById("viewer-placeholder");
const connectionStatus = document.getElementById("connection-status");
const parameterStatus = document.getElementById("parameter-status");
const cloudFrame = document.getElementById("cloud-frame");
const normalCount = document.getElementById("normal-count");
const obstacleCount = document.getElementById("obstacle-count");
const cloudRate = document.getElementById("cloud-rate");
// Viewer memakai konvensi RViz/ROS: bidang XY sebagai ground dan Z sebagai up.
const WORLD_UP_AXIS = [0, 0, 1];
const CAMERA_FOV_Y = Math.PI / 4;
const DEFAULT_CAMERA_YAW = Math.PI / 4;
const DEFAULT_CAMERA_PITCH = Math.PI / 4;
const ORBIT_ROTATION_SPEED = 0.005;
const MAX_CAMERA_PITCH = Math.PI / 2 - 0.02;
const MIN_CAMERA_DISTANCE = 0.25;
const MAX_CAMERA_DISTANCE = 500;

const cropConfig = {
    crop_frame: "zed_left_camera_frame",
    min_x: 0.0,
    max_x: 5.0,
    min_y: -5.0,
    max_y: 5.0,
    min_z: -1.5,
    max_z: 1.5,
    cropbox_pitch: 0.0,
    display_voxel_size: 0.20,
    max_display_points: 20000,
    processing_rate: 10.0,
};

let ros = null;
let topicsSubscribed = false;
let reconnectTimer = null;
let cloudMessages = 0;

function setParameterStatus(message, type = "") {
    parameterStatus.textContent = message;
    parameterStatus.className = `parameter-status ${type}`.trim();
}

function setConnectionStatus(connected, message) {
    connectionStatus.textContent = message;
    connectionStatus.className = `connection-status ${connected ? "connected" : "disconnected"}`;
}

function base64ToBytes(value) {
    const binary = window.atob(value);
    const bytes = new Uint8Array(binary.length);

    for (let index = 0; index < binary.length; index += 1) {
        bytes[index] = binary.charCodeAt(index);
    }

    return bytes;
}

function getPointCloudBytes(message) {
    if (typeof message.data === "string") {
        return base64ToBytes(message.data);
    }

    return new Uint8Array(message.data || []);
}

function readPointField(dataView, offset, field, isBigEndian) {
    if (field.datatype === 7) {
        return dataView.getFloat32(offset + field.offset, !isBigEndian);
    }

    if (field.datatype === 8) {
        return dataView.getFloat64(offset + field.offset, !isBigEndian);
    }

    return Number.NaN;
}

function decodePointCloud(message) {
    const xField = (message.fields || []).find((field) => field.name === "x");
    const yField = (message.fields || []).find((field) => field.name === "y");
    const zField = (message.fields || []).find((field) => field.name === "z");

    if (!xField || !yField || !zField || !message.point_step) {
        return { positions: new Float32Array(0), count: 0 };
    }

    const bytes = getPointCloudBytes(message);
    const dataView = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    const width = Number(message.width || 0);
    const height = Number(message.height || 1);
    const pointCount = width * height;
    const pointStep = Number(message.point_step);
    const rowStep = Number(message.row_step || width * pointStep);
    const maxBrowserPoints = 100000;
    const stride = Math.max(1, Math.ceil(pointCount / maxBrowserPoints));
    const positions = [];

    for (let index = 0; index < pointCount; index += stride) {
        const row = Math.floor(index / width);
        const column = index % width;
        const offset = row * rowStep + column * pointStep;

        if (offset + pointStep > dataView.byteLength) {
            break;
        }

        const x = readPointField(dataView, offset, xField, message.is_bigendian);
        const y = readPointField(dataView, offset, yField, message.is_bigendian);
        const z = readPointField(dataView, offset, zField, message.is_bigendian);

        if (Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(z)) {
            positions.push(x, y, z);
        }
    }

    return {
        positions: new Float32Array(positions),
        count: positions.length / 3,
    };
}

function createShader(gl, type, source) {
    const shader = gl.createShader(type);
    gl.shaderSource(shader, source);
    gl.compileShader(shader);

    if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS)) {
        throw new Error(gl.getShaderInfoLog(shader));
    }

    return shader;
}

function createProgram(gl, vertexSource, fragmentSource) {
    const program = gl.createProgram();
    gl.attachShader(program, createShader(gl, gl.VERTEX_SHADER, vertexSource));
    gl.attachShader(program, createShader(gl, gl.FRAGMENT_SHADER, fragmentSource));
    gl.linkProgram(program);

    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
        throw new Error(gl.getProgramInfoLog(program));
    }

    return program;
}

function vectorSubtract(a, b) {
    return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function vectorCross(a, b) {
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
}

function vectorNormalize(vector) {
    const length = Math.hypot(vector[0], vector[1], vector[2]) || 1;
    return [vector[0] / length, vector[1] / length, vector[2] / length];
}

function matrixMultiply(a, b) {
    const result = new Float32Array(16);

    for (let column = 0; column < 4; column += 1) {
        for (let row = 0; row < 4; row += 1) {
            result[column * 4 + row] =
                a[row] * b[column * 4] +
                a[4 + row] * b[column * 4 + 1] +
                a[8 + row] * b[column * 4 + 2] +
                a[12 + row] * b[column * 4 + 3];
        }
    }

    return result;
}

function createPerspective(fov, aspect, near, far) {
    const scale = 1 / Math.tan(fov / 2);
    const range = 1 / (near - far);

    return new Float32Array([
        scale / aspect, 0, 0, 0,
        0, scale, 0, 0,
        0, 0, (near + far) * range, -1,
        0, 0, near * far * 2 * range, 0,
    ]);
}

function createLookAt(eye, target, up) {
    const zAxis = vectorNormalize(vectorSubtract(eye, target));
    const xAxis = vectorNormalize(vectorCross(up, zAxis));
    const yAxis = vectorCross(zAxis, xAxis);

    // WebGL membaca array matriks sebagai column-major. Basis kamera harus
    // menjadi baris dari transformasi view; menaruh setiap axis sebagai satu
    // kolom membuat orbit yaw terlihat seperti camera roll.
    return new Float32Array([
        xAxis[0], yAxis[0], zAxis[0], 0,
        xAxis[1], yAxis[1], zAxis[1], 0,
        xAxis[2], yAxis[2], zAxis[2], 0,
        -(xAxis[0] * eye[0] + xAxis[1] * eye[1] + xAxis[2] * eye[2]),
        -(yAxis[0] * eye[0] + yAxis[1] * eye[1] + yAxis[2] * eye[2]),
        -(zAxis[0] * eye[0] + zAxis[1] * eye[1] + zAxis[2] * eye[2]),
        1,
    ]);
}

class PointCloudRenderer {
    constructor(canvasElement) {
        this.canvas = canvasElement;
        this.gl = canvasElement.getContext("webgl", {
            antialias: false,
            alpha: false,
            powerPreference: "high-performance",
        });

        if (!this.gl) {
            throw new Error("WebGL tidak tersedia pada browser ini.");
        }

        const vertexSource = `
            attribute vec3 a_position;
            uniform mat4 u_matrix;
            uniform float u_point_size;
            void main() {
                gl_Position = u_matrix * vec4(a_position, 1.0);
                gl_PointSize = u_point_size;
            }
        `;
        const fragmentSource = `
            precision mediump float;
            uniform vec3 u_color;
            uniform float u_alpha;
            void main() {
                gl_FragColor = vec4(u_color, u_alpha);
            }
        `;

        this.program = createProgram(this.gl, vertexSource, fragmentSource);
        this.positionLocation = this.gl.getAttribLocation(this.program, "a_position");
        this.matrixLocation = this.gl.getUniformLocation(this.program, "u_matrix");
        this.pointSizeLocation = this.gl.getUniformLocation(this.program, "u_point_size");
        this.colorLocation = this.gl.getUniformLocation(this.program, "u_color");
        this.alphaLocation = this.gl.getUniformLocation(this.program, "u_alpha");

        this.normalBuffer = this.gl.createBuffer();
        this.obstacleBuffer = this.gl.createBuffer();
        this.boxBuffer = this.gl.createBuffer();
        this.boxSurfaceBuffer = this.gl.createBuffer();
        this.axesBuffer = this.gl.createBuffer();
        this.gridBuffer = this.gl.createBuffer();

        this.normalCount = 0;
        this.obstacleCount = 0;
        this.boxCount = 0;
        this.boxSurfaceCount = 0;
        this.gridEnabled = true;
        this.camera = {
            yaw: DEFAULT_CAMERA_YAW,
            pitch: DEFAULT_CAMERA_PITCH,
            distance: 24,
            target: [0, 0, 7.5],
            worldUp: WORLD_UP_AXIS,
        };

        this.updateAxes();
        this.updateGrid();
        this.updateBox(cropConfig);
        this.fitCameraToBox(cropConfig);
        this.bindControls();
        this.resize();
        window.addEventListener("resize", () => this.resize());
        requestAnimationFrame(() => this.render());
    }

    getCameraPose() {
        const cosPitch = Math.cos(this.camera.pitch);
        const eye = [
            this.camera.target[0] + Math.cos(this.camera.yaw) * cosPitch * this.camera.distance,
            this.camera.target[1] + Math.sin(this.camera.yaw) * cosPitch * this.camera.distance,
            this.camera.target[2] + Math.sin(this.camera.pitch) * this.camera.distance,
        ];
        const zAxis = vectorNormalize(vectorSubtract(eye, this.camera.target));
        const xAxis = vectorNormalize(vectorCross(this.camera.worldUp, zAxis));
        const yAxis = vectorCross(zAxis, xAxis);

        return { eye, xAxis, yAxis, zAxis };
    }

    bindControls() {
        let activePointerId = null;
        let dragMode = "orbit";
        let lastX = 0;
        let lastY = 0;

        // Pointer events harus tetap menjadi milik viewer pada perangkat sentuh.
        this.canvas.style.touchAction = "none";

        this.canvas.addEventListener("pointerdown", (event) => {
            if (activePointerId !== null || ![0, 1, 2].includes(event.button)) {
                return;
            }

            event.preventDefault();
            activePointerId = event.pointerId;

            if (event.button === 2 && event.shiftKey) {
                dragMode = "move-z";
            } else if (event.button === 2) {
                dragMode = "dolly";
            } else if (event.button === 1 || event.shiftKey) {
                dragMode = "pan";
            } else {
                dragMode = "orbit";
            }

            lastX = event.clientX;
            lastY = event.clientY;
            this.canvas.classList.add("dragging");
            this.canvas.setPointerCapture(event.pointerId);
        });

        this.canvas.addEventListener("pointermove", (event) => {
            if (event.pointerId !== activePointerId) {
                return;
            }

            const deltaX = event.clientX - lastX;
            const deltaY = event.clientY - lastY;
            lastX = event.clientX;
            lastY = event.clientY;

            if (dragMode === "pan") {
                const { xAxis, yAxis } = this.getCameraPose();
                const viewportHeight = Math.max(1, this.canvas.clientHeight);
                const visibleHeight = 2 * this.camera.distance * Math.tan(CAMERA_FOV_Y / 2);
                const worldUnitsPerPixel = visibleHeight / viewportHeight;

                this.camera.target[0] += (-xAxis[0] * deltaX + yAxis[0] * deltaY) * worldUnitsPerPixel;
                this.camera.target[1] += (-xAxis[1] * deltaX + yAxis[1] * deltaY) * worldUnitsPerPixel;
                this.camera.target[2] += (-xAxis[2] * deltaX + yAxis[2] * deltaY) * worldUnitsPerPixel;
            } else if (dragMode === "dolly") {
                this.dolly(deltaY * 0.01);
            } else if (dragMode === "move-z") {
                this.camera.target[2] += deltaY * 0.01 * this.camera.distance;
            } else {
                // Sama dengan OrbitViewController RViz: drag menggeser scene
                // mengikuti mouse, sehingga posisi kamera bergerak berlawanan.
                this.camera.yaw -= deltaX * ORBIT_ROTATION_SPEED;
                this.camera.pitch = Math.max(
                    -MAX_CAMERA_PITCH,
                    Math.min(
                        MAX_CAMERA_PITCH,
                        this.camera.pitch + deltaY * ORBIT_ROTATION_SPEED
                    )
                );

                // Hindari nilai yaw yang terus membesar setelah banyak putaran.
                this.camera.yaw = Math.atan2(
                    Math.sin(this.camera.yaw),
                    Math.cos(this.camera.yaw)
                );
            }
        });

        const stopDragging = (event) => {
            if (event.pointerId !== activePointerId) {
                return;
            }

            activePointerId = null;
            this.canvas.classList.remove("dragging");
            if (this.canvas.hasPointerCapture(event.pointerId)) {
                this.canvas.releasePointerCapture(event.pointerId);
            }
        };

        this.canvas.addEventListener("pointerup", stopDragging);
        this.canvas.addEventListener("pointercancel", stopDragging);
        this.canvas.addEventListener("lostpointercapture", (event) => {
            if (event.pointerId === activePointerId) {
                activePointerId = null;
                this.canvas.classList.remove("dragging");
            }
        });
        this.canvas.addEventListener("contextmenu", (event) => event.preventDefault());
        this.canvas.addEventListener("wheel", (event) => {
            event.preventDefault();

            let deltaPixels = event.deltaY;
            if (event.deltaMode === WheelEvent.DOM_DELTA_LINE) {
                deltaPixels *= 16;
            } else if (event.deltaMode === WheelEvent.DOM_DELTA_PAGE) {
                deltaPixels *= Math.max(1, this.canvas.clientHeight);
            }

            // Membatasi satu event mencegah lonjakan dari mouse/driver tertentu.
            deltaPixels = Math.max(-200, Math.min(200, deltaPixels));
            if (event.shiftKey) {
                this.camera.target[2] += deltaPixels * 0.0015 * this.camera.distance;
            } else {
                this.dolly(deltaPixels * 0.0015);
            }
        }, { passive: false });
    }

    dolly(logarithmicDelta) {
        this.camera.distance *= Math.exp(logarithmicDelta);
        this.camera.distance = Math.max(
            MIN_CAMERA_DISTANCE,
            Math.min(MAX_CAMERA_DISTANCE, this.camera.distance)
        );
    }

    resize() {
        const ratio = window.devicePixelRatio || 1;
        const width = Math.max(1, Math.floor(this.canvas.clientWidth * ratio));
        const height = Math.max(1, Math.floor(this.canvas.clientHeight * ratio));

        if (this.canvas.width !== width || this.canvas.height !== height) {
            this.canvas.width = width;
            this.canvas.height = height;
        }
    }

    updateCloud(type, positions) {
        const buffer = type === "normal" ? this.normalBuffer : this.obstacleBuffer;
        this.gl.bindBuffer(this.gl.ARRAY_BUFFER, buffer);
        this.gl.bufferData(this.gl.ARRAY_BUFFER, positions, this.gl.DYNAMIC_DRAW);

        if (type === "normal") {
            this.normalCount = positions.length / 3;
        } else {
            this.obstacleCount = positions.length / 3;
        }
    }

    updateBox(config) {
        const x0 = Number(config.min_x);
        const x1 = Number(config.max_x);
        const y0 = Number(config.min_y);
        const y1 = Number(config.max_y);
        const z0 = Number(config.min_z);
        const z1 = Number(config.max_z);
        const pitch = Number(config.cropbox_pitch) * Math.PI / 180;
        const cosPitch = Math.cos(pitch);
        const sinPitch = Math.sin(pitch);
        const rotateCorner = ([x, y, z]) => {
            return [
                cosPitch * x + sinPitch * z,
                y,
                -sinPitch * x + cosPitch * z,
            ];
        };
        const corners = [
            [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
            [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
        ].map(rotateCorner);
        const edges = [
            [0, 1], [1, 2], [2, 3], [3, 0],
            [4, 5], [5, 6], [6, 7], [7, 4],
            [0, 4], [1, 5], [2, 6], [3, 7],
        ];
        const vertices = [];
        const surfaceIndices = [
            [0, 1, 2], [0, 2, 3],
            [4, 6, 5], [4, 7, 6],
            [0, 4, 5], [0, 5, 1],
            [1, 5, 6], [1, 6, 2],
            [2, 6, 7], [2, 7, 3],
            [3, 7, 4], [3, 4, 0],
        ];
        const surfaceVertices = [];

        edges.forEach(([start, end]) => {
            vertices.push(...corners[start], ...corners[end]);
        });

        surfaceIndices.forEach((triangle) => {
            triangle.forEach((index) => surfaceVertices.push(...corners[index]));
        });

        this.gl.bindBuffer(this.gl.ARRAY_BUFFER, this.boxBuffer);
        this.gl.bufferData(
            this.gl.ARRAY_BUFFER,
            new Float32Array(vertices),
            this.gl.STATIC_DRAW
        );
        this.boxCount = vertices.length / 3;
        this.gl.bindBuffer(this.gl.ARRAY_BUFFER, this.boxSurfaceBuffer);
        this.gl.bufferData(
            this.gl.ARRAY_BUFFER,
            new Float32Array(surfaceVertices),
            this.gl.STATIC_DRAW
        );
        this.boxSurfaceCount = surfaceVertices.length / 3;
    }

    fitCameraToBox(config) {
        const x0 = Number(config.min_x);
        const x1 = Number(config.max_x);
        const y0 = Number(config.min_y);
        const y1 = Number(config.max_y);
        const z0 = Number(config.min_z);
        const z1 = Number(config.max_z);

        const centerX = (x0 + x1) * 0.5;
        const centerY = (y0 + y1) * 0.5;
        const centerZ = (z0 + z1) * 0.5;
        const pitch = Number(config.cropbox_pitch) * Math.PI / 180;
        this.camera.target = [
            Math.cos(pitch) * centerX + Math.sin(pitch) * centerZ,
            centerY,
            -Math.sin(pitch) * centerX + Math.cos(pitch) * centerZ,
        ];
        const radius = Math.hypot(x1 - x0, y1 - y0, z1 - z0) / 2;
        const aspect = Math.max(0.01, this.canvas.clientWidth / Math.max(1, this.canvas.clientHeight));
        const horizontalFov = 2 * Math.atan(Math.tan(CAMERA_FOV_Y / 2) * aspect);
        const limitingFov = Math.min(CAMERA_FOV_Y, horizontalFov);

        this.camera.distance = Math.min(
            MAX_CAMERA_DISTANCE,
            Math.max(4, radius / Math.sin(limitingFov / 2) * 1.1)
        );
    }

    updateAxes() {
        const size = 2;
        const vertices = [
            0, 0, 0, size, 0, 0,
            0, 0, 0, 0, size, 0,
            0, 0, 0, 0, 0, size,
        ];

        this.gl.bindBuffer(this.gl.ARRAY_BUFFER, this.axesBuffer);
        this.gl.bufferData(
            this.gl.ARRAY_BUFFER,
            new Float32Array(vertices),
            this.gl.STATIC_DRAW
        );
    }

    updateGrid() {
        const vertices = [];
        const size = 20;
        const step = 1;

        for (let value = -size; value <= size; value += step) {
            vertices.push(-size, value, 0, size, value, 0);
            vertices.push(value, -size, 0, value, size, 0);
        }

        this.gl.bindBuffer(this.gl.ARRAY_BUFFER, this.gridBuffer);
        this.gl.bufferData(
            this.gl.ARRAY_BUFFER,
            new Float32Array(vertices),
            this.gl.STATIC_DRAW
        );
        this.gridCount = vertices.length / 3;
    }

    resetView() {
        this.camera.yaw = DEFAULT_CAMERA_YAW;
        this.camera.pitch = DEFAULT_CAMERA_PITCH;
        this.fitCameraToBox(cropConfig);
    }

    drawBuffer(buffer, count, matrix, color, alpha, primitive, pointSize) {
        if (!count) {
            return;
        }

        this.gl.bindBuffer(this.gl.ARRAY_BUFFER, buffer);
        this.gl.enableVertexAttribArray(this.positionLocation);
        this.gl.vertexAttribPointer(
            this.positionLocation,
            3,
            this.gl.FLOAT,
            false,
            0,
            0
        );
        this.gl.uniformMatrix4fv(this.matrixLocation, false, matrix);
        this.gl.uniform3fv(this.colorLocation, color);
        this.gl.uniform1f(this.alphaLocation, alpha);
        this.gl.uniform1f(this.pointSizeLocation, pointSize);
        this.gl.drawArrays(primitive, 0, count);
    }

    render() {
        this.resize();
        const gl = this.gl;
        const aspect = this.canvas.width / Math.max(1, this.canvas.height);
        const target = this.camera.target;
        const { eye } = this.getCameraPose();
        const projection = createPerspective(CAMERA_FOV_Y, aspect, 0.05, 1000);
        const view = createLookAt(eye, target, this.camera.worldUp);
        const matrix = matrixMultiply(projection, view);

        gl.viewport(0, 0, this.canvas.width, this.canvas.height);
        gl.clearColor(0.043, 0.071, 0.125, 1);
        gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
        gl.enable(gl.DEPTH_TEST);
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        gl.useProgram(this.program);

        this.drawBuffer(this.gridBuffer, this.gridEnabled ? this.gridCount : 0,
            matrix, [0.18, 0.24, 0.34], 0.35, gl.LINES, 1);
        this.drawBuffer(this.axesBuffer, 6, matrix, [0.9, 0.35, 0.35], 0.9, gl.LINES, 1);
        gl.depthMask(false);
        this.drawBuffer(this.boxSurfaceBuffer, this.boxSurfaceCount, matrix,
            [1.0, 0.65, 0.05], 0.12, gl.TRIANGLES, 1);
        gl.depthMask(true);
        this.drawBuffer(this.boxBuffer, this.boxCount, matrix, [1.0, 0.65, 0.05], 0.85, gl.LINES, 1);
        this.drawBuffer(this.normalBuffer, this.normalCount, matrix, [0.65, 0.70, 0.76], 0.95, gl.POINTS, 2.5);
        this.drawBuffer(this.obstacleBuffer, this.obstacleCount, matrix, [0.95, 0.12, 0.12], 1.0, gl.POINTS, 4.0);

        requestAnimationFrame(() => this.render());
    }
}

let renderer = null;

try {
    renderer = new PointCloudRenderer(canvas);
} catch (error) {
    viewerPlaceholder.textContent = error.message;
    console.error(error);
}

function updateFieldValues(config) {
    document.getElementById("crop-frame").value = config.crop_frame;
    document.getElementById("min-x").value = config.min_x;
    document.getElementById("max-x").value = config.max_x;
    document.getElementById("min-y").value = config.min_y;
    document.getElementById("max-y").value = config.max_y;
    document.getElementById("min-z").value = config.min_z;
    document.getElementById("max-z").value = config.max_z;
    document.getElementById("cropbox-pitch").value = config.cropbox_pitch;
    document.getElementById("display-voxel-size").value = config.display_voxel_size;
    document.getElementById("max-display-points").value = config.max_display_points;
    document.getElementById("processing-rate").value = config.processing_rate;
}

function readFieldValues() {
    return {
        crop_frame: document.getElementById("crop-frame").value.trim(),
        min_x: Number(document.getElementById("min-x").value),
        max_x: Number(document.getElementById("max-x").value),
        min_y: Number(document.getElementById("min-y").value),
        max_y: Number(document.getElementById("max-y").value),
        min_z: Number(document.getElementById("min-z").value),
        max_z: Number(document.getElementById("max-z").value),
        cropbox_pitch: Number(document.getElementById("cropbox-pitch").value),
        display_voxel_size: Number(document.getElementById("display-voxel-size").value),
        max_display_points: Number.parseInt(document.getElementById("max-display-points").value, 10),
        processing_rate: Number(document.getElementById("processing-rate").value),
    };
}

function validateFieldValues(config) {
    return config.crop_frame &&
        Number.isFinite(config.min_x) && Number.isFinite(config.max_x) &&
        Number.isFinite(config.min_y) && Number.isFinite(config.max_y) &&
        Number.isFinite(config.min_z) && Number.isFinite(config.max_z) &&
        config.min_x < config.max_x && config.min_y < config.max_y &&
        config.min_z < config.max_z &&
        Number.isFinite(config.cropbox_pitch) &&
        Number.isFinite(config.display_voxel_size) && config.display_voxel_size > 0 &&
        Number.isInteger(config.max_display_points) && config.max_display_points > 0 &&
        Number.isFinite(config.processing_rate) && config.processing_rate >= 0;
}

function publishParameters(config) {
    const cropboxTopic = new ROSLIB.Topic({
        ros,
        name: "/obstacle_detection/cropbox_config",
        messageType: "std_msgs/msg/Float64MultiArray",
        queue_size: 1,
    });
    const frameTopic = new ROSLIB.Topic({
        ros,
        name: "/obstacle_detection/crop_frame",
        messageType: "std_msgs/msg/String",
        queue_size: 1,
    });

    cropboxTopic.publish(new ROSLIB.Message({
        layout: { dim: [], data_offset: 0 },
        // Keep the legacy parameter order and append cropbox_pitch last.
        data: [
            config.min_x,
            config.max_x,
            config.min_y,
            config.max_y,
            config.min_z,
            config.max_z,
            config.display_voxel_size,
            config.max_display_points,
            config.processing_rate,
            config.cropbox_pitch,
        ],
    }));
    frameTopic.publish(new ROSLIB.Message({ data: config.crop_frame }));

    Object.assign(cropConfig, config);
    if (renderer) {
        renderer.updateBox(cropConfig);
    }
    setParameterStatus("Parameter cropbox dikirim secara realtime.", "success");

    window.setTimeout(loadCropboxState, 250);
}

function formatRosError(error) {
    if (!error) {
        return "unknown error";
    }

    if (typeof error === "string") {
        return error;
    }

    if (error.message) {
        return error.message;
    }

    try {
        return JSON.stringify(error);
    } catch (serializationError) {
        return "unable to serialize ROS error";
    }
}

function loadCropboxState() {
    if (!ros || !ros.isConnected) {
        return;
    }

    const service = new ROSLIB.Service({
        ros,
        name: "/obstacle_detection/get_cropbox_state",
        serviceType: "std_srvs/srv/Trigger",
    });
    const request = new ROSLIB.ServiceRequest({});

    service.callService(request, (response) => {
        if (!response.success) {
            setParameterStatus(`Node menolak state: ${response.message}`, "error");
            return;
        }

        try {
            const state = JSON.parse(response.message);
            if (!validateFieldValues(state)) {
                throw new Error("state cropbox dari node tidak valid");
            }

            Object.assign(cropConfig, state);
            updateFieldValues(cropConfig);
            if (renderer) {
                renderer.updateBox(cropConfig);
            }
            setParameterStatus("State cropbox terbaru diterima dari node.", "success");
        } catch (error) {
            setParameterStatus(`State cropbox tidak valid: ${formatRosError(error)}`, "error");
        }
    }, (error) => {
        setParameterStatus(`Gagal membaca state cropbox: ${formatRosError(error)}`, "error");
    });
}

function subscribeTopics() {
    if (topicsSubscribed) {
        return;
    }

    topicsSubscribed = true;

    const normalTopic = new ROSLIB.Topic({
        ros,
        name: "/obstacle_detection/normal_cloud",
        messageType: "sensor_msgs/msg/PointCloud2",
        queue_size: 1,
    });
    const obstacleTopic = new ROSLIB.Topic({
        ros,
        name: "/obstacle_detection/obstacle_cloud",
        messageType: "sensor_msgs/msg/PointCloud2",
        queue_size: 1,
    });
    normalTopic.subscribe((message) => {
        const cloud = decodePointCloud(message);
        if (renderer) {
            renderer.updateCloud("normal", cloud.positions);
        }
        normalCount.textContent = cloud.count.toLocaleString("id-ID");
        cloudFrame.textContent = `Frame: ${message.header?.frame_id || "-"}`;
        viewerPlaceholder.classList.add("hidden");
    });

    obstacleTopic.subscribe((message) => {
        const cloud = decodePointCloud(message);
        if (renderer) {
            renderer.updateCloud("obstacle", cloud.positions);
        }
        obstacleCount.textContent = cloud.count.toLocaleString("id-ID");
        cloudFrame.textContent = `Frame: ${message.header?.frame_id || "-"}`;
        viewerPlaceholder.classList.add("hidden");
        cloudMessages += 1;
    });
}

function connectROS() {
    if (ros) {
        return;
    }

    setConnectionStatus(false, "Connecting to ROS bridge...");
    ros = new ROSLIB.Ros({ url: ROSBRIDGE_URL });

    ros.on("connection", () => {
        topicsSubscribed = false;
        setConnectionStatus(true, "ROS bridge connected");
        subscribeTopics();
        loadCropboxState();
    });

    ros.on("close", () => {
        setConnectionStatus(false, "ROS bridge disconnected");
        ros = null;
        topicsSubscribed = false;

        if (!reconnectTimer) {
            reconnectTimer = window.setTimeout(() => {
                reconnectTimer = null;
                connectROS();
            }, 3000);
        }
    });

    ros.on("error", (error) => {
        console.error("ROS bridge error:", error);
        setConnectionStatus(false, "ROS bridge error");
    });
}

document.getElementById("apply-parameters").addEventListener("click", () => {
    const config = readFieldValues();

    if (!validateFieldValues(config)) {
        setParameterStatus("Nilai cropbox atau display tidak valid.", "error");
        return;
    }

    if (!ros || !ros.isConnected) {
        setParameterStatus("ROS bridge belum terhubung.", "error");
        return;
    }

    setParameterStatus("Mengirim parameter ke node...");
    publishParameters(config);
});

document.getElementById("reset-view").addEventListener("click", () => {
    if (renderer) {
        renderer.resetView();
    }
});

document.getElementById("toggle-grid").addEventListener("click", (event) => {
    if (!renderer) {
        return;
    }

    renderer.gridEnabled = !renderer.gridEnabled;
    event.currentTarget.textContent = renderer.gridEnabled ? "Grid" : "Grid off";
});

window.setInterval(() => {
    cloudRate.textContent = `${cloudMessages} Hz`;
    cloudMessages = 0;
}, 1000);

updateFieldValues(cropConfig);
connectROS();
