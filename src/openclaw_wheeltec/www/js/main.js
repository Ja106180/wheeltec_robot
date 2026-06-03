window.onload = function () {
    console.log("ROS3D RViz Dashboard (WHEELTEC Ackermann) initializing...");

    function safeUI(id, action) {
        const el = document.getElementById(id);
        if (el) action(el);
    }

    // 1. ROS Connection
    const ros = new ROSLIB.Ros({ url: 'ws://' + window.location.hostname + ':9090' });
    ros.on('connection', () => {
        console.log('Connected to websocket server.');
        safeUI('conn-status', el => { el.innerText = '在线'; el.className = 'status-badge online'; });
        updateMapList();
        updateRouteList();
    });
    ros.on('error', () => safeUI('conn-status', el => { el.innerText = '连接错误'; el.className = 'status-badge offline'; }));
    ros.on('close', () => safeUI('conn-status', el => { el.innerText = '离线'; el.className = 'status-badge offline'; }));

    // 2. ROS3D Viewer
    const mapCanvas = document.getElementById('map-canvas');
    const viewer = new ROS3D.Viewer({
        divID: 'map-canvas',
        width: mapCanvas.offsetWidth,
        height: mapCanvas.offsetHeight,
        antialias: true,
        background: '#111111',
        cameraPose: { x: 0, y: 0, z: 15 },
        displayTips: false
    });

    window.addEventListener('resize', () => viewer.resize(mapCanvas.offsetWidth, mapCanvas.offsetHeight));

    // 3. Event Management & View Control State
    const toolOverlay = document.createElement('div');
    toolOverlay.style.position = 'absolute';
    toolOverlay.style.top = '0';
    toolOverlay.style.left = '0';
    toolOverlay.style.width = '100%';
    toolOverlay.style.height = '100%';
    toolOverlay.style.zIndex = '9999';
    toolOverlay.style.display = 'none';
    toolOverlay.style.cursor = 'crosshair';
    toolOverlay.style.touchAction = 'none';
    mapCanvas.style.position = 'relative';
    mapCanvas.appendChild(toolOverlay);

    // 4. RViz Layers
    const grid = new THREE.GridHelper(20, 100, 0x333333, 0x222222); // 0.2m (20cm) squares
    grid.rotation.x = Math.PI / 2;
    viewer.scene.add(grid);

    // WHEELTEC odom frame corresponds to map if localized, but fixed to 'map'
    const tfClient = new ROSLIB.TFClient({
        ros: ros,
        angularThres: 0.01,
        transThres: 0.01,
        rate: 5.0,
        fixedFrame: 'map'
    });

    new ROS3D.OccupancyGridClient({
        ros: ros,
        tfClient: tfClient,
        rootObject: viewer.scene,
        continuous: true,
        color: { r: 255, g: 255, b: 255, a: 1.0 },
        opacity: 0.8
    });

    // WHEELTEC scan topic is /scan
    const rawScan = new ROS3D.LaserScan({
        ros: ros,
        tfClient: tfClient,
        rootObject: viewer.scene,
        topic: '/scan',
        material: { size: 0.12, color: 0xff3366, transparent: true, opacity: 0.8 }
    });

    // 4.1 Debug Cloud (Processed Points from C++)
    const debugScan = new ROS3D.PointCloud2({
        ros: ros,
        tfClient: tfClient,
        rootObject: viewer.scene,
        topic: '/openclaw/debug_cloud',
        material: { size: 0.25, color: 0x00ff00, transparent: true, opacity: 0.9 }
    });
    // Always visible for overlap check as requested
    debugScan.visible = true;

    // Robot & Trajectory (WHEELTEC Ackermann dimensions: 0.83m x 0.56m)
    const robotBox = new THREE.Mesh(
        new THREE.BoxGeometry(0.83, 0.56, 0.20),
        new THREE.MeshBasicMaterial({ color: 0x00ffcc, transparent: true, opacity: 0.4 })
    );
    // Align visual center with footprint (Midpoint between front 0.7m and rear -0.13m)
    robotBox.position.set(0.285, 0, 0.10); 

    const boxLines = new THREE.LineSegments(new THREE.EdgesGeometry(robotBox.geometry), new THREE.LineBasicMaterial({ color: 0x00ffcc, linewidth: 2 }));
    boxLines.position.copy(robotBox.position);

    const axes = new THREE.AxesHelper(0.8);
    const arrowHelper = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.20), 0.5, 0xffcc00);

    const robotContainer = new THREE.Object3D();
    robotContainer.add(robotBox, boxLines, axes, arrowHelper);
    robotContainer.visible = false;
    viewer.scene.add(robotContainer);

    const trailLine = new THREE.Line(
        new THREE.BufferGeometry().addAttribute('position', new THREE.BufferAttribute(new Float32Array(300), 3)),
        new THREE.LineBasicMaterial({ color: 0x00ffcc, transparent: true, opacity: 0.6, linewidth: 2 })
    );
    trailLine.frustumCulled = false;
    viewer.scene.add(trailLine);

    let trailHistory = [];
    let lastPose = { x: 0, y: 0 };
    // WHEELTEC base frame is base_footprint
    tfClient.subscribe('base_footprint', (tf) => {
        robotContainer.position.set(tf.translation.x, tf.translation.y, 0.05);
        robotContainer.quaternion.set(tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w);
        robotContainer.visible = true;
        safeUI('robot-pose', el => el.innerText = `${tf.translation.x.toFixed(2)}, ${tf.translation.y.toFixed(2)}`);
        
        // --- Patrol System (Direct cmd_vel for Ackermann) ---
        // Intermediate points: direct heading control via cmd_vel (no move_base = no reversing)
        // Final point only: uses move_base/goal for precise arrival
        const PATROL_GLIDE = 0.6;
        const PATROL_SPEED = 0.18;
        const PATROL_KP = 1.2;
        const PATROL_MAX_ANGULAR = 0.35;
        
        if (isPatrolling && currentPatrolIndex < patrolPoints.length) {
            const target = patrolPoints[currentPatrolIndex];
            const dist = Math.hypot(tf.translation.x - target.x, tf.translation.y - target.y);
            const isFinalPoint = (currentPatrolIndex === patrolPoints.length - 1);
            
            if (isFinalPoint) {
                // Final point: let move_base handle it (goal was already published at start or previous transition)
                if (dist < 0.3) {
                    isPatrolling = false;
                    console.log("[巡航系统] 到达终点，收工！");
                    const tip = document.createElement('div');
                    tip.innerText = "✅ 全自动巡航任务圆满完成！";
                    tip.style.cssText = "position:fixed;top:10%;left:50%;transform:translateX(-50%);background:#4caf50;color:#fff;padding:10px 20px;border-radius:5px;z-index:100000;box-shadow:0 2px 10px rgba(0,0,0,0.5);";
                    document.body.appendChild(tip);
                    setTimeout(() => tip.remove(), 4000);
                }
            } else {
                // Intermediate point: DIRECT cmd_vel heading control (bypass move_base entirely)
                if (dist < PATROL_GLIDE) {
                    // Close enough, advance to next point
                    currentPatrolIndex++;
                    const nextTarget = patrolPoints[currentPatrolIndex];
                    const nextIsFinal = (currentPatrolIndex === patrolPoints.length - 1);
                    
                    if (nextIsFinal) {
                        // Switch to move_base for the final point
                        goalTopic.publish(new ROSLIB.Message({
                            header: { seq: 0, stamp: { secs: 0, nsecs: 0 }, frame_id: 'map' },
                            pose: { position: { x: nextTarget.x, y: nextTarget.y, z: 0 }, orientation: { x: nextTarget.qx, y: nextTarget.qy, z: nextTarget.qz, w: nextTarget.qw } }
                        }));
                    }
                    console.log(`[巡航系统] 打卡第 ${currentPatrolIndex} 个点 (${dist.toFixed(2)}m)，奔向第 ${currentPatrolIndex + 1} 个点`);
                } else {
                    // Steer toward target using heading P-controller
                    const robotQuat = tf.rotation;
                    const siny = 2.0 * (robotQuat.w * robotQuat.z + robotQuat.x * robotQuat.y);
                    const cosy = 1.0 - 2.0 * (robotQuat.y * robotQuat.y + robotQuat.z * robotQuat.z);
                    const robotYaw = Math.atan2(siny, cosy);
                    
                    const targetYaw = Math.atan2(target.y - tf.translation.y, target.x - tf.translation.x);
                    let headingError = targetYaw - robotYaw;
                    while (headingError > Math.PI) headingError -= 2 * Math.PI;
                    while (headingError < -Math.PI) headingError += 2 * Math.PI;
                    
                    let steer = PATROL_KP * headingError;
                    steer = Math.max(-PATROL_MAX_ANGULAR, Math.min(PATROL_MAX_ANGULAR, steer));
                    const turnRatio = Math.abs(headingError) / Math.PI;
                    const speed = PATROL_SPEED * Math.max(0.3, 1.0 - turnRatio);
                    
                    cmdVelTopic.publish(new ROSLIB.Message({
                        linear: { x: speed, y: 0, z: 0 },
                        angular: { x: 0, y: 0, z: steer }
                    }));
                }
            }
        }

        if (Math.pow(tf.translation.x - lastPose.x, 2) + Math.pow(tf.translation.y - lastPose.y, 2) > 0.01) {
            trailHistory.push(new THREE.Vector3(tf.translation.x, tf.translation.y, 0.02));
            if (trailHistory.length > 100) trailHistory.shift();
            const posAttr = trailLine.geometry.attributes.position;
            for (let i = 0; i < 100; i++) {
                const pt = trailHistory[i] || trailHistory[trailHistory.length - 1] || new THREE.Vector3();
                posAttr.array[i * 3] = pt.x; posAttr.array[i * 3 + 1] = pt.y; posAttr.array[i * 3 + 2] = pt.z;
            }
            posAttr.needsUpdate = true;
            lastPose = { x: tf.translation.x, y: tf.translation.y };
        }
    });

    // 5. RViz Interaction
    let currentTool = 'none';
    let isDragging = false;
    let dragStartPos = null;
    
    let rectMesh = null;
    const clearRegionClient = new ROSLIB.Service({ ros: ros, name: '/map_manager/clear_region', serviceType: 'openclaw_wheeltec/ClearRegion' });

    // --- 6. Hierarchical Navigation Route ---
    let currentRouteData = { goals: [] };
    let labelingState = 'none'; // 'goal', 'waypoint'
    let currentGoal = null;
    const routeVisualGroup = new THREE.Object3D();
    viewer.scene.add(routeVisualGroup);

    const listRoutesSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/list_routes', serviceType: 'openclaw_wheeltec/ListRoutes' });
    const saveRouteSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/save_route', serviceType: 'openclaw_wheeltec/SaveRoute' });
    const loadRouteSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/load_route', serviceType: 'openclaw_wheeltec/LoadRoute' });
    const deleteRouteSrv = new ROSLIB.Service({ ros: ros, name: '/map_manager/delete_route', serviceType: 'openclaw_wheeltec/DeleteRoute' });
    const executeGoalSrv = new ROSLIB.Service({ ros: ros, name: '/route_skill_node/execute_goal', serviceType: 'openclaw_wheeltec/ExecuteGoal' });
    const toggleFollowerSrv = new ROSLIB.Service({ ros: ros, name: '/lidar_follower/toggle', serviceType: 'openclaw_wheeltec/ToggleFollower' });
    const toggleDepthFollowerSrv = new ROSLIB.Service({ ros: ros, name: '/depth_follower/toggle', serviceType: 'openclaw_wheeltec/ToggleFollower' });
    const toggleAutoMoveSrv = new ROSLIB.Service({ ros: ros, name: '/obstacle_stop/toggle', serviceType: 'openclaw_wheeltec/ToggleFollower' });

    // Helper to create 3D text sprites
    function makeTextSprite(message, parameters) {
        if (parameters === undefined) parameters = {};
        const fontface = parameters.hasOwnProperty("fontface") ? parameters["fontface"] : "Arial";
        const fontsize = parameters.hasOwnProperty("fontsize") ? parameters["fontsize"] : 32;
        const canvas = document.createElement('canvas');
        const context = canvas.getContext('2d');
        context.font = "Bold " + fontsize + "px " + fontface;
        const metrics = context.measureText(message);
        const textWidth = metrics.width;
        
        canvas.width = textWidth + 10;
        canvas.height = fontsize + 10;
        context.font = "Bold " + fontsize + "px " + fontface;
        context.fillStyle = "rgba(0, 255, 204, 1.0)"; // OpenClaw Cyan
        context.fillText(message, 5, fontsize);
        
        const texture = new THREE.Texture(canvas);
        texture.needsUpdate = true;
        const spriteMaterial = new THREE.SpriteMaterial({ map: texture });
        const sprite = new THREE.Sprite(spriteMaterial);
        sprite.scale.set(0.5, 0.25, 1);
        return sprite;
    }

    function drawRouteVisuals() {
        while(routeVisualGroup.children.length > 0) routeVisualGroup.remove(routeVisualGroup.children[0]);
        
        // Draw all saved goals
        const allGoals = [...currentRouteData.goals];
        // CRITICAL: Also draw the goal currently being labeled for real-time feedback
        if (currentGoal && currentGoal.pose) {
            allGoals.push(currentGoal);
        }

        if (allGoals.length === 0) return;

        const sphereGeo = new THREE.SphereGeometry(0.1, 12, 12);
        const goalMat = new THREE.MeshBasicMaterial({ color: 0x00ffcc });
        const wpMat = new THREE.MeshBasicMaterial({ color: 0xffaa00 });
        const lineMat = new THREE.LineBasicMaterial({ color: 0x00ffcc, linewidth: 1, transparent: true, opacity: 0.5 });

        allGoals.forEach((g, gIdx) => {
            const positions = [];
            const goalLetter = g.name ? g.name.toUpperCase() : "?";

            // Add waypoints
            g.waypoints.forEach((wp, wIdx) => {
                const mesh = new THREE.Mesh(sphereGeo, wpMat);
                mesh.position.set(wp.x, wp.y, 0.05);
                routeVisualGroup.add(mesh);
                positions.push(wp.x, wp.y, 0.05);

                // Add Waypoint Number Label (e.g. "1")
                const label = makeTextSprite((wIdx+1).toString(), { fontsize: 24 });
                label.position.set(wp.x, wp.y, 0.25);
                label.scale.set(0.3, 0.15, 1);
                routeVisualGroup.add(label);
            });

            // Add goal
            const gMesh = new THREE.Mesh(sphereGeo, goalMat);
            gMesh.position.set(g.pose.x, g.pose.y, 0.05);
            routeVisualGroup.add(gMesh);
            positions.push(g.pose.x, g.pose.y, 0.05);

            // Add Goal Letter Label (e.g. "A")
            const gLabel = makeTextSprite(goalLetter, { fontsize: 40 });
            gLabel.position.set(g.pose.x, g.pose.y, 0.35);
            routeVisualGroup.add(gLabel);

            // Create line sequence
            if (positions.length > 3) {
                const geo = new THREE.BufferGeometry();
                const posArray = new Float32Array(positions);
                if (geo.setAttribute) geo.setAttribute('position', new THREE.BufferAttribute(posArray, 3));
                else if (geo.addAttribute) geo.addAttribute('position', new THREE.BufferAttribute(posArray, 3));
                routeVisualGroup.add(new THREE.Line(geo, lineMat));
            }
        });
    }

    function showPrompt(html, actions) {
        const box = document.createElement('div');
        box.className = 'modal-prompt';
        box.style.cssText = "position:fixed;top:50%;left:50%;transform:translate(-50%,-50%);background:#222;border:2px solid #00ffcc;padding:25px;z-index:100001;color:#fff;border-radius:10px;text-align:center;box-shadow:0 0 20px rgba(0,255,204,0.3);";
        box.innerHTML = html;
        document.body.appendChild(box);

        Object.keys(actions).forEach(id => {
            const btn = box.querySelector('#' + id);
            if (btn) btn.onclick = () => { document.body.removeChild(box); actions[id](); };
        });
    }

    function startRouteLabeling() {
        currentRouteData = { goals: [] };
        drawRouteVisuals();
        labelingState = 'goal';
        setTool('route_label');
        alert("【开始路线标点】\n1. 请在地图上点击标出第一个主目标点 (A)\n2. 标好后会提示您是否添加辅助导航点");
    }

    // 6. Multi-point Patrol
    let patrolPoints = [];
    let isPatrolling = false;
    let currentPatrolIndex = 0;
    const patrolGroup = new THREE.Object3D();
    viewer.scene.add(patrolGroup);

    const interactionArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.15), 0.6, 0x00ff00, 0.2, 0.1);
    interactionArrow.line.material.linewidth = 4;
    interactionArrow.visible = false;
    viewer.scene.add(interactionArrow);

    const initialPoseTopic = new ROSLIB.Topic({ ros: ros, name: '/initialpose', messageType: 'geometry_msgs/PoseWithCovarianceStamped' });
    const goalTopic = new ROSLIB.Topic({ ros: ros, name: '/move_base_simple/goal', messageType: 'geometry_msgs/PoseStamped' });

    function getMousePos(event) {
        const rect = mapCanvas.getBoundingClientRect();
        const clientX = event.clientX !== undefined ? event.clientX : (event.touches && event.touches.length > 0 ? event.touches[0].clientX : 0);
        const clientY = event.clientY !== undefined ? event.clientY : (event.touches && event.touches.length > 0 ? event.touches[0].clientY : 0);

        const mouse = new THREE.Vector2(
            ((clientX - rect.left) / mapCanvas.offsetWidth) * 2 - 1,
            -((clientY - rect.top) / mapCanvas.offsetHeight) * 2 + 1
        );
        const raycaster = new THREE.Raycaster();
        raycaster.setFromCamera(mouse, viewer.camera);
        const target = new THREE.Vector3(NaN, NaN, NaN);
        raycaster.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), target);
        return target;
    }

    toolOverlay.addEventListener('pointerdown', (e) => {
        if (currentTool === 'none') return;
        
        e.stopPropagation();
        e.preventDefault();
        if (toolOverlay.setPointerCapture) toolOverlay.setPointerCapture(e.pointerId);
        
        const pos = getMousePos(e);
        if (!isFinite(pos.x) || !isFinite(pos.y)) return;

        isDragging = true;
        dragStartPos = pos;
        dragStartPos.z = 0.15;
        
        if (currentTool === 'clear_noise') {
            if (!rectMesh) {
                const geo = new THREE.PlaneGeometry(1, 1);
                const mat = new THREE.MeshBasicMaterial({ color: 0xff3366, transparent: true, opacity: 0.4, side: THREE.DoubleSide });
                rectMesh = new THREE.Mesh(geo, mat);
                rectMesh.position.z = 0.1;
                viewer.scene.add(rectMesh);
            }
            rectMesh.scale.set(0.001, 0.001, 1);
            rectMesh.position.set(pos.x, pos.y, 0.1);
            rectMesh.visible = true;
            return;
        }

        // --- Priority: 0. Simple tools should not always show arrow ---
        if (currentTool === 'patrol_add') {
            interactionArrow.visible = false;
        } else {
            interactionArrow.position.copy(dragStartPos);
            interactionArrow.setDirection(new THREE.Vector3(1, 0, 0));
            interactionArrow.setLength(0.6);
            if (interactionArrow.line && interactionArrow.line.material) interactionArrow.line.material.color.setHex(0x00ff00);
            if (interactionArrow.cone && interactionArrow.cone.material) interactionArrow.cone.material.color.setHex(0x00ff00);
            
            if (currentTool === 'route_label') {
                interactionArrow.visible = (labelingState === 'goal');
            } else {
                interactionArrow.visible = true;
            }
        }
    });

    toolOverlay.addEventListener('pointermove', (e) => {
        if (!isDragging) return;
        e.stopPropagation();
        e.preventDefault();

        const dragCurrentPos = getMousePos(e);
        if (!isFinite(dragCurrentPos.x) || !isFinite(dragCurrentPos.y)) return;

        if (currentTool === 'clear_noise' && rectMesh) {
            const width = Math.abs(dragCurrentPos.x - dragStartPos.x);
            const height = Math.abs(dragCurrentPos.y - dragStartPos.y);
            rectMesh.scale.set(Math.max(width, 0.02), Math.max(height, 0.02), 1);
            rectMesh.position.x = (dragStartPos.x + dragCurrentPos.x) / 2;
            rectMesh.position.y = (dragStartPos.y + dragCurrentPos.y) / 2;
            return;
        }

        const dir = new THREE.Vector3().subVectors(dragCurrentPos, dragStartPos);
        dir.z = 0;
        
        if (dir.length() > 0.02) {
            interactionArrow.setDirection(dir.normalize());
            interactionArrow.setLength(Math.max(0.6, dir.length()));
        }
    });

    toolOverlay.addEventListener('pointerup', (e) => {
        if (!isDragging) return;
        e.stopPropagation();
        e.preventDefault();
        
        isDragging = false;
        
        const endPos = getMousePos(e);
        if (!isFinite(endPos.x) || !isFinite(endPos.y)) {
            if (rectMesh) rectMesh.visible = false;
            interactionArrow.visible = false;
            setTool('none');
            return;
        }

        // --- Priority: 1. Multi-point Patrol (Current tool) ---
        if (currentTool === 'patrol_add') {
            console.log(`[Patrol] Point dropped: ${dragStartPos.x.toFixed(3)}, ${dragStartPos.y.toFixed(3)}`);
            
            let newPoint = { x: dragStartPos.x, y: dragStartPos.y, qx: 0, qy: 0, qz: 0, qw: 1 };
            
            if (patrolPoints.length > 0) {
                // 让上一个点指向当前这一个新点
                let prev = patrolPoints[patrolPoints.length - 1];
                let dx = newPoint.x - prev.x;
                let dy = newPoint.y - prev.y;
                let yaw = Math.atan2(dy, dx);
                let q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);
                prev.qx = q.x; prev.qy = q.y; prev.qz = q.z; prev.qw = q.w;
                
                // 当前点默认延续上一段的朝向，防止最后一个点朝向突变
                newPoint.qx = q.x; newPoint.qy = q.y; newPoint.qz = q.z; newPoint.qw = q.w;
            }
            
            patrolPoints.push(newPoint);
            drawPatrolRoute();
            return; // Stay in the tool for continuous marking
        }

        // --- Priority: 2. Clear Noise ---
        if (currentTool === 'clear_noise') {
            const mapSelect = document.getElementById('select-maps');
            const mapName = mapSelect ? mapSelect.value : null;
            if (!mapName) {
                if (rectMesh) rectMesh.visible = false;
                alert("请先在左侧选择当前正在使用的地图名称再进行清理！");
                setTool('none');
                return;
            }
            const x_min = Math.min(dragStartPos.x, endPos.x);
            const x_max = Math.max(dragStartPos.x, endPos.x);
            const y_min = Math.min(dragStartPos.y, endPos.y);
            const y_max = Math.max(dragStartPos.y, endPos.y);

            if (Math.abs(x_max - x_min) < 0.1 || Math.abs(y_max - y_min) < 0.1) {
                if (rectMesh) rectMesh.visible = false;
                setTool('none');
            } else {
                const box = document.createElement('div');
                box.style.position = 'fixed';
                box.style.top = '50%';
                box.style.left = '50%';
                box.style.transform = 'translate(-50%, -50%)';
                box.style.background = '#222';
                box.style.border = '2px solid #ff3366';
                box.style.padding = '25px';
                box.style.zIndex = '100000';
                box.style.color = '#fff';
                box.style.borderRadius = '10px';
                box.style.textAlign = 'center';
                
                box.innerHTML = `
                    <h3 style="color:#ff3366; margin-top:0;">⚠️ 地图修编确认</h3>
                    <p style="font-size:16px;">您即将永久擦除红色框选的这一块区域信息！<br/>操作不可逆，请确认是否继续？</p>
                    <div style="display:flex; justify-content:space-around; margin-top:25px;">
                        <button id="btn-cancel-clear" class="btn" style="flex:1; margin-right:10px;">点错了取消</button>
                        <button id="btn-confirm-clear" class="btn btn-danger" style="flex:1; margin-left:10px;">马上清除</button>
                    </div>
                `;
                document.body.appendChild(box);

                document.getElementById('btn-cancel-clear').onclick = () => {
                    document.body.removeChild(box);
                    if (rectMesh) rectMesh.visible = false;
                    setTool('none');
                };

                document.getElementById('btn-confirm-clear').onclick = () => {
                    document.body.removeChild(box);
                    if (rectMesh) rectMesh.visible = false;
                    
                    const req = new ROSLIB.ServiceRequest({ map_name: mapName, x_min: x_min, y_min: y_min, x_max: x_max, y_max: y_max });
                    clearRegionClient.callService(req, (res) => {
                        const tip = document.createElement('div');
                        tip.innerText = "执行结果: \n" + res.message;
                        tip.style.position = 'fixed';
                        tip.style.top = '10%'; tip.style.left = '50%'; tip.style.transform = 'translateX(-50%)';
                        tip.style.background = '#4caf50'; tip.style.color = '#fff';
                        tip.style.padding = '10px 20px'; tip.style.borderRadius = '5px'; tip.style.zIndex='100000';
                        document.body.appendChild(tip);
                        setTimeout(() => document.body.removeChild(tip), 3000);
                    });
                    setTool('none');
                };
            }
            return;
        }

        if (currentTool === 'route_label') {
            const dir = new THREE.Vector3().subVectors(endPos, dragStartPos);
            dir.z = 0;
            let yaw = Math.atan2(dir.y, dir.x);
            if (dir.length() < 0.02) yaw = 0;
            const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);

            if (labelingState === 'goal') {
                const goalName = String.fromCharCode(65 + currentRouteData.goals.length); // A, B, C...
                currentGoal = { name: goalName.toLowerCase(), pose: { x: dragStartPos.x, y: dragStartPos.y, z: 0, qx: q.x, qy: q.y, qz: q.z, qw: q.w }, waypoints: [] };
                drawRouteVisuals(); // Show the new goal point
                
                showPrompt(`<h3>📍 目标点 ${goalName} 已标定</h3><p>是否需要为 ${goalName} 点添加辅助导航点？<br/>(让小车先绕路经过某些点，最终再到达 ${goalName})</p>
                    <div style="display:flex;gap:10px;margin-top:20px;">
                        <button id="p-add-wp" class="btn btn-primary" style="flex:1">需要添加辅助点</button>
                        <button id="p-next-goal" class="btn" style="flex:1">不需要，标下一个主点</button>
                        <button id="p-finish" class="btn" style="flex:1;background:#4caf50;color:#fff;border:none;">全部标完并保存</button>
                    </div>`, {
                    'p-add-wp': () => { labelingState = 'waypoint'; },
                    'p-next-goal': () => { currentRouteData.goals.push(currentGoal); currentGoal = null; drawRouteVisuals(); labelingState = 'goal'; },
                    'p-finish': () => { currentRouteData.goals.push(currentGoal); currentGoal = null; finalizeRoute(); }
                });
            } else if (labelingState === 'waypoint') {
                currentGoal.waypoints.push({ x: dragStartPos.x, y: dragStartPos.y, z: 0 }); // 不传朝向，由Python端自动计算切线
                drawRouteVisuals();
                const wpIdx = currentGoal.waypoints.length;
                showPrompt(`<h3>✨ 辅助点 ${wpIdx} 已添加</h3><p>您想继续为 ${currentGoal.name.toUpperCase()} 添加辅助点，还是结束？</p>
                    <div style="display:flex;gap:10px;margin-top:20px;">
                        <button id="p-wp-cont" class="btn btn-primary" style="flex:1">继续添加</button>
                        <button id="p-wp-done" class="btn" style="flex:1">结束该组辅助点</button>
                    </div>`, {
                    'p-wp-cont': () => { labelingState = 'waypoint'; },
                    'p-wp-done': () => { 
                        const finishedName = currentGoal ? currentGoal.name.toUpperCase() : "";
                        currentRouteData.goals.push(currentGoal); 
                        currentGoal = null;
                        drawRouteVisuals();
                        showPrompt(`<h3>主点 ${finishedName} 的分组已完成</h3><p>还要继续在地图上标下一个大点（如点位B）吗？</p>
                            <div style="display:flex;gap:10px;margin-top:20px;">
                                <button id="p-go-next" class="btn btn-primary" style="flex:1">标下一个主点</button>
                                <button id="p-go-finish" class="btn" style="flex:1;background:#4caf50;color:#fff;border:none;">标完了，保存路线</button>
                            </div>`, {
                            'p-go-next': () => { labelingState = 'goal'; },
                            'p-go-finish': () => { finalizeRoute(); }
                        });
                    }
                });
            }
            interactionArrow.visible = false;
            return;
        }

        interactionArrow.visible = false;

        // Calculate distance dragged
        const dragDist = dragStartPos.distanceTo(endPos);
        let yaw = 0;

        if (dragDist < 0.2) {
            // OPTIMIZATION: If user just clicks or drags very little, 
            // set orientation to 'Forward' relative to current robot position.
            // This prevents the car from thinking it needs to U-turn.
             const currentRobotPos = { x: 0, y: 0 }; // Default relative
             if (tfClient) {
                 // Try to get actual robot pose to face the goal
                 yaw = Math.atan2(dragStartPos.y - 0, dragStartPos.x - 0); // Simplified relative to 0,0
             }
        } else {
            const dir = new THREE.Vector3().subVectors(endPos, dragStartPos);
            dir.z = 0;
            yaw = Math.atan2(dir.y, dir.x);
        }

        const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);
        const rosHeader = { seq: 0, stamp: { secs: 0, nsecs: 0 }, frame_id: 'map' };


        if (currentTool === 'pose') {
            initialPoseTopic.publish(new ROSLIB.Message({
                header: rosHeader,
                pose: {
                    pose: { position: { x: dragStartPos.x, y: dragStartPos.y, z: 0 }, orientation: { x: q.x, y: q.y, z: q.z, w: q.w } },
                    covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.06]
                }
            }));
        } else if (currentTool === 'goal') {
            goalTopic.publish(new ROSLIB.Message({
                header: rosHeader,
                pose: { position: { x: dragStartPos.x, y: dragStartPos.y, z: 0 }, orientation: { x: q.x, y: q.y, z: q.z, w: q.w } }
            }));
        }
        setTool('none');
    });

    toolOverlay.addEventListener('pointercancel', (e) => {
        if (!isDragging) return;
        isDragging = false;
        if (rectMesh) rectMesh.visible = false;
        interactionArrow.visible = false;
        setTool('none');
    });

    function drawPatrolRoute() {
        while(patrolGroup.children.length > 0) {
            patrolGroup.remove(patrolGroup.children[0]);
        }
        if (patrolPoints.length === 0) return;

        const geometry = new THREE.BufferGeometry();
        const positions = new Float32Array(patrolPoints.length * 3);
        patrolPoints.forEach((pt, i) => {
            positions[i*3] = pt.x;
            positions[i*3+1] = pt.y;
            positions[i*3+2] = 0.05;
        });
        
        if (geometry.setAttribute) {
            geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
        } else if (geometry.addAttribute) {
            geometry.addAttribute('position', new THREE.BufferAttribute(positions, 3));
        }
        
        const lineMaterial = new THREE.LineBasicMaterial({ color: 0xffaa00, linewidth: 3 });
        patrolGroup.add(new THREE.Line(geometry, lineMaterial));

        const sphereGeo = new THREE.SphereGeometry(0.12, 16, 16);
        const matNormal = new THREE.MeshBasicMaterial({ color: 0xffaa00 });
        const matEnd = new THREE.MeshBasicMaterial({ color: 0xff3366 });

        patrolPoints.forEach((pt, index) => {
            const sphere = new THREE.Mesh(sphereGeo, index === patrolPoints.length - 1 ? matEnd : matNormal);
            sphere.position.set(pt.x, pt.y, 0.05);
            patrolGroup.add(sphere);
        });
    }

    function setTool(tool) {
        if (currentTool === tool) tool = 'none';
        currentTool = tool;
        safeUI('btn-pose-estimate', el => el.classList.toggle('btn-primary', tool === 'pose'));
        safeUI('btn-nav-goal', el => el.classList.toggle('btn-primary', tool === 'goal'));
        safeUI('btn-patrol-add', el => el.classList.toggle('btn-primary', tool === 'patrol_add'));
        safeUI('btn-clear-noise', el => {
            if (tool === 'clear_noise') {
                el.style.backgroundColor = '#ff3366';
                el.style.color = '#ffffff';
            } else {
                el.style.backgroundColor = '';
                el.style.color = '#ff3366';
            }
        });

        if (tool !== 'none') {
            toolOverlay.style.display = 'block';
        } else {
            toolOverlay.style.display = 'none';
        }
    }

    safeUI('btn-pose-estimate', el => el.onclick = () => setTool('pose'));
    safeUI('btn-nav-goal', el => el.onclick = () => setTool('goal'));
    safeUI('btn-clear-noise', el => el.onclick = () => setTool('clear_noise'));
    safeUI('btn-patrol-add', el => el.onclick = () => setTool('patrol_add'));

    safeUI('btn-route-label', el => el.onclick = startRouteLabeling);

    function updateRouteList() {
        new ROSLIB.Service({ ros: ros, name: '/map_manager/list_routes', serviceType: 'openclaw_wheeltec/ListRoutes' }).callService(new ROSLIB.ServiceRequest({}), (res) => {
            if (res.success) {
                safeUI('select-routes', select => {
                    select.innerHTML = '<option value="">-- 选择已有路线 --</option>';
                    res.routes.forEach(r => {
                        const opt = document.createElement('option');
                        opt.value = r; opt.innerText = r;
                        select.appendChild(opt);
                    });
                });
            }
        });
    }

    function finalizeRoute() {
        setTool('none');
        labelingState = 'none';
        const name = prompt("请输入此导航路线组的名称：", "route_" + new Date().getHours() + new Date().getMinutes());
        if (name) {
            saveRouteSrv.callService(new ROSLIB.ServiceRequest({ route_name: name, route_json: JSON.stringify(currentRouteData) }), (res) => {
                alert(res.message);
                if (res.success) {
                    updateRouteList(); // Refresh list after saving
                }
            });
        }
    }

    safeUI('btn-load-route', el => el.onclick = () => {
        const name = document.getElementById('select-routes').value;
        if (name) loadRouteSrv.callService(new ROSLIB.ServiceRequest({ route_name: name }), res => alert(res.message));
    });

    safeUI('btn-delete-route', el => el.onclick = () => {
        const name = document.getElementById('select-routes').value;
        if (name && confirm("确定要删除路线 [" + name + "] 吗？")) {
            deleteRouteSrv.callService(new ROSLIB.ServiceRequest({ route_name: name }), res => { alert(res.message); updateRouteList(); });
        }
    });

    safeUI('btn-execute-goal', el => el.onclick = () => {
        const goalName = document.getElementById('input-goal-name').value;
        if (!goalName) { alert("司令，请输入要执行的目标名称（如 A, B 或 C）"); return; }
        executeGoalSrv.callService(new ROSLIB.ServiceRequest({ goal_name: goalName }), res => {
            if (res.success) document.getElementById('btn-execute-goal').innerHTML = "🚀 运行中...";
            else alert("启动失败: " + res.message);
        });
    });

    safeUI('btn-follower-on', el => el.onclick = () => {
        toggleFollowerSrv.callService(new ROSLIB.ServiceRequest({ enable: true }), res => {
            if (res.success) el.innerHTML = "✅ 随行中...";
            else alert("无法开启: " + res.message);
        });
    });

    safeUI('btn-follower-off', el => el.onclick = () => {
        toggleFollowerSrv.callService(new ROSLIB.ServiceRequest({ enable: false }), res => {
            if (res.success) {
                document.getElementById('btn-follower-on').innerHTML = "✅ 开启随行";
                alert("智能激光随行已关闭。");
            }
            else alert("关闭失败: " + res.message);
        });
    });

    safeUI('btn-depth-follower-on', el => el.onclick = () => {
        toggleDepthFollowerSrv.callService(new ROSLIB.ServiceRequest({ enable: true }), res => {
            if (res.success) el.innerHTML = "✅ 随行中...";
            else alert("无法开启: " + res.message);
        });
    });

    safeUI('btn-depth-follower-off', el => el.onclick = () => {
        toggleDepthFollowerSrv.callService(new ROSLIB.ServiceRequest({ enable: false }), res => {
            if (res.success) {
                document.getElementById('btn-depth-follower-on').innerHTML = "✅ 开启随行";
                alert("智能深度随行已关闭。");
            }
            else alert("关闭失败: " + res.message);
        });
    });

    safeUI('btn-auto-move-on', el => el.onclick = () => {
        toggleAutoMoveSrv.callService(new ROSLIB.ServiceRequest({ enable: true }), res => {
            if (res.success) el.innerHTML = "🚀 前进中...";
            else alert("无法开启: " + res.message);
        });
    });

    safeUI('btn-auto-move-off', el => el.onclick = () => {
        toggleAutoMoveSrv.callService(new ROSLIB.ServiceRequest({ enable: false }), res => {
            if (res.success) {
                document.getElementById('btn-auto-move-on').innerHTML = "🚀 启动前进";
                alert("自动前进功能已关闭。");
            }
            else alert("关闭失败: " + res.message);
        });
    });

    safeUI('btn-patrol-clear', el => el.onclick = () => {
        isPatrolling = false;
        patrolPoints = [];
        drawPatrolRoute();
    });

    safeUI('btn-patrol-start', el => el.onclick = () => {
        if (patrolPoints.length === 0) {
            alert("司令，路线还没画呢！请先点击【地图落子标点】在图上布防！");
            return;
        }
        setTool('none');
        isPatrolling = true;
        currentPatrolIndex = 0;
        
        // If only 1 point (it's the final), send to move_base
        // Otherwise the TF callback heading controller handles intermediate points directly
        if (patrolPoints.length === 1) {
            const first = patrolPoints[0];
            goalTopic.publish(new ROSLIB.Message({
                header: { seq: 0, stamp: { secs: 0, nsecs: 0 }, frame_id: 'map' },
                pose: { position: { x: first.x, y: first.y, z: 0 }, orientation: { x: first.qx, y: first.qy, z: first.qz, w: first.qw } }
            }));
        }
        console.log(`[巡航系统] 启动! ${patrolPoints.length} 个巡逻点，直接转向控制模式`);
    });

    // 6. Dual Joystick & Keyboard Control (Ackermann style)
    const cmdVelTopic = new ROSLIB.Topic({ ros: ros, name: '/cmd_vel', messageType: 'geometry_msgs/Twist' });
    let moveVel = { x: 0, y: 0, r: 0 };
    let activeJoysticks = 0;
    const inputL = document.getElementById('input-linear');
    const inputA = document.getElementById('input-angular');

    // 键盘控制状态
    const keysPressed = {};
    window.addEventListener('keydown', (e) => { keysPressed[e.key.toLowerCase()] = true; });
    window.addEventListener('keyup', (e) => { keysPressed[e.key.toLowerCase()] = false; });

    // Left joystick: ONLY forward/backward
    try {
        const lZone = document.getElementById('joystick-left');
        if (lZone) {
            const managerL = nipplejs.create({ zone: lZone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#00ffcc', lockY: true });
            managerL.on('move', (evt, data) => {
                const dist = Math.min(data.distance / 75, 1.0);
                const max = (inputL ? parseFloat(inputL.value) : 0.2) || 0.2;
                // Since it's lockY, we only care about up/down. Let's use the explicit y-distance.
                const vectorY = data.vector.y; // positive is up
                moveVel.x = vectorY * max;
                moveVel.y = 0; // Explicitly zero for Ackermann
            });
            managerL.on('start', () => activeJoysticks++);
            managerL.on('end', () => { activeJoysticks--; moveVel.x = 0; moveVel.y = 0; });
        }
        // Right joystick: ONLY left/right rotation
        const rZone = document.getElementById('joystick-right');
        if (rZone) {
            const managerR = nipplejs.create({ zone: rZone, mode: 'static', position: { left: '50%', top: '50%' }, color: '#ff3366', lockX: true });
            managerR.on('move', (evt, data) => {
                const max = (inputA ? parseFloat(inputA.value) : 1.0) || 1.0;
                const vectorX = data.vector.x; // positive is right
                // Left is positive rotation (standard ROS body frame)
                moveVel.r = -vectorX * max;
            });
            managerR.on('start', () => activeJoysticks++);
            managerR.on('end', () => { activeJoysticks--; moveVel.r = 0; });
        }
    } catch(e) { console.error(e); }

    function sendStop() { cmdVelTopic.publish(new ROSLIB.Message({ linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } })); }
    
    let isMoving = false;
    setInterval(() => {
        let kbX = 0, kbR = 0;
        // 只有当焦点不在输入框时才响应键盘
        if (document.activeElement.tagName !== 'INPUT' && document.activeElement.tagName !== 'TEXTAREA') {
            const maxL = (inputL ? parseFloat(inputL.value) : 0.2) || 0.2;
            const maxA = (inputA ? parseFloat(inputA.value) : 1.0) || 1.0;
            if (keysPressed['w'] || keysPressed['arrowup']) kbX += maxL;
            if (keysPressed['s'] || keysPressed['arrowdown']) kbX -= maxL;
            if (keysPressed['a'] || keysPressed['arrowleft']) kbR += maxA;
            if (keysPressed['d'] || keysPressed['arrowright']) kbR -= maxA;
        }

        const currentMoving = (activeJoysticks > 0 || kbX !== 0 || kbR !== 0);

        if (currentMoving) {
            const finalX = moveVel.x + kbX;
            let finalR = moveVel.r + kbR;

            // 对于阿克曼倒车，反转角速度使得打方向盘的方向符合直觉
            if (finalX < 0) finalR = -finalR;

            cmdVelTopic.publish(new ROSLIB.Message({
                linear: { x: finalX, y: 0, z: 0 },
                angular: { x: 0, y: 0, z: finalR }
            }));
            isMoving = true;
        } else if (isMoving) {
            sendStop();
            isMoving = false;
        }
    }, 50);

    // 7. Video & Services
    const video = document.getElementById('video-feed');
    if (video) video.src = 'http://' + window.location.hostname + ':8080/stream?topic=/camera/rgb/image_raw';
    safeUI('btn-mirror-video', el => el.onclick = () => video && video.classList.toggle('mirror'));
    
    safeUI('btn-stop-nav', el => el.onclick = () => {
        isPatrolling = false;
        new ROSLIB.Topic({ ros: ros, name: '/move_base/cancel', messageType: 'actionlib_msgs/GoalID' }).publish(new ROSLIB.Message({}));
        sendStop();
    });

    // 8. Map Management
    function updateMapList() {
        new ROSLIB.Service({ ros: ros, name: '/map_manager/list_maps', serviceType: 'openclaw_wheeltec/ListMaps' }).callService(new ROSLIB.ServiceRequest({}), (res) => {
            if (res.success) {
                safeUI('select-maps', select => {
                    select.innerHTML = '<option value="">-- 请选择 --</option>';
                    res.maps.forEach(m => {
                        const opt = document.createElement('option');
                        opt.value = m; opt.innerText = m;
                        select.appendChild(opt);
                    });
                });
            }
        });
    }
    safeUI('btn-start-mapping', el => el.onclick = () => {
        new ROSLIB.Service({ ros: ros, name: '/map_manager/start_mapping', serviceType: 'std_srvs/Trigger' }).callService(new ROSLIB.ServiceRequest({}), (res) => { alert(res.message); if(res.success) el.classList.add('btn-primary'); });
    });
    safeUI('btn-save-map', el => el.onclick = () => {
        const name = prompt("请输入地图名称：", "map_" + new Date().getHours() + new Date().getMinutes());
        if (name) new ROSLIB.Service({ ros: ros, name: '/map_manager/save_map', serviceType: 'openclaw_wheeltec/SaveMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => { alert(res.message); updateMapList(); });
    });
    safeUI('btn-load-map', el => el.onclick = () => {
        const name = document.getElementById('select-maps').value;
        if (name) new ROSLIB.Service({ ros: ros, name: '/map_manager/load_map', serviceType: 'openclaw_wheeltec/LoadMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => { alert(res.message); safeUI('btn-start-mapping', b => b.classList.remove('btn-primary')); });
    });
    safeUI('btn-delete-map', el => el.onclick = () => {
        const name = document.getElementById('select-maps').value;
        if (name && confirm("确定要删除地图 [" + name + "] 吗？")) {
            new ROSLIB.Service({ ros: ros, name: '/map_manager/delete_map', serviceType: 'openclaw_wheeltec/DeleteMap' }).callService(new ROSLIB.ServiceRequest({ map_name: name }), (res) => { alert(res.message); updateMapList(); });
        }
    });

    // Fix button layouts slightly by resetting the class correctly
    window.addEventListener('load', () => {
        setTimeout(updateMapList, 1500); 
        // grid_resolution: 0.05
        // weight_kinematics_forward_drive: 800.0
        setTimeout(updateRouteList, 1500);
    });
};
