// Ancient ruins asset : https://sketchfab.com/3d-models/ancient-ruins-5da77fdce0cd46b395cbbdcce7eb17a7
// by https://sketchfab.com/fedorzabelin
// Firefly asset : https://sketchfab.com/3d-models/lowpoly-firefly-5effa6605b5545f2915da8b8fff8fa48
// by https://sketchfab.com/caledhril_01

function fixMaterials(scene, exclude) {
    scene.materials.forEach(material => {
        // Disable back-face culling
        material.backFaceCulling = false;

        // Handle alpha settings
        material.alphaMode = BABYLON.Constants.ALPHA_DISABLE;
        material.transparencyMode = null;
        material.needAlphaBlending = () => false;
        material.needAlphaTesting = () => true;
        material.usePhysicalLightFalloff = false;

        // Process texture sampling
        const textures = [
            material.diffuseTexture,
            material.albedoTexture,
            material.opacityTexture,
            material.emissiveTexture,
            material.bumpTexture,
            material.normalTexture,
            material.metallicTexture,
            material.roughnessTexture,
            material.reflectionTexture
        ].filter(Boolean);

        textures.forEach(tex => {
            if (!tex.name.includes("Ground")) {
                tex.updateSamplingMode(BABYLON.Texture.NEAREST_NEAREST);
            }
        });
    });
}

async function createNavigationPluginAsync() {
    const isFirefox = navigator.userAgent.includes("Firefox");
    if (!isFirefox) {
        return await ADDONS.CreateNavigationPluginAsync();
    } else {
        // Navigation relies on runtime injected importmaps, which are not
        // supported in Firefox. Load recast via Playground's es-module-shims.
        const recastVersion = "0.43.0";
        const recastBase = "https://unpkg.com/@recast-navigation";
        
        // The importShim global comes from https://cdn.jsdelivr.net/npm/es-module-shims@2.6.2/dist/es-module-shims.js
        importShim.addImportMap({
            imports: {
                "@recast-navigation/core": `${recastBase}/core@${recastVersion}/dist/index.mjs`,
                "@recast-navigation/wasm": `${recastBase}/wasm@${recastVersion}/dist/recast-navigation.wasm-compat.js`,
                "@recast-navigation/generators": `${recastBase}/generators@${recastVersion}/dist/index.mjs`,
            },
        });
        
        const [core, generators] = await Promise.all([
            importShim(`${recastBase}/core@${recastVersion}/dist/index.mjs`),
            importShim(`${recastBase}/generators@${recastVersion}/dist/index.mjs`),
        ]);
        
        const recast = { ...core, ...generators };
        await recast.init();
        
        return await ADDONS.CreateNavigationPluginAsync({ instance: recast });
    }
}

export const createScene = async function () {
    engine.displayLoadingUI();
    var _checkSupport = function() {
        if (engine.getCaps().texelFetch && engine.getCaps().colorBufferFloat && engine.getCaps().blendFloat) {
            return true;
        }

        engine.hideLoadingUI();
        
        const panel = BABYLON.GUI.AdvancedDynamicTexture.CreateFullscreenUI("UI");

        const textNOk = engine.isWebGPU ? "** This device does not support meet requiremets. **" : " ** WebGL on this device doesn't meet requirements. Try with WebGPU instead. **";
    
    
        const info = new BABYLON.GUI.TextBlock();
        info.text = textNOk;
        info.width = "100%";
        info.paddingLeft = "5px";
        info.paddingRight = "5px";
        info.textHorizontalAlignment = BABYLON.GUI.Control.HORIZONTAL_ALIGNMENT_CENTER;
        info.textVerticalAlignment = BABYLON.GUI.Control.VERTICAL_ALIGNMENT_CENTER;
        info.color = "red";
        info.fontSize = "24px";
        info.fontStyle = "bold";
        info.textWrapping = true;
        panel.addControl(info); 

        return false;
    };

    // This creates a basic Babylon Scene object (non-mesh)
    var scene = new BABYLON.Scene(engine);

    scene.clearColor.set(0,0,0,1.);

    // This creates and positions a free camera (non-mesh)
    var camera = new BABYLON.ArcRotateCamera("camera1", 1,1.6,20,new BABYLON.Vector3(0, 4, -4), scene);
    camera.lowerBetaLimit = 0.1;
    camera.upperBetaLimit = 1.5;
    camera.lowerRadiusLimit = 6;
    camera.upperRadiusLimit = 30;

    // This attaches the camera to the canvas
    camera.attachControl(canvas, true);
    if (!_checkSupport()) {
        return scene;
    }

    const navigationPlugin = await createNavigationPluginAsync();

    var plane = BABYLON.MeshBuilder.CreateGround("defground", {width: 25, height: 25}, scene);
    plane.position.z = -5;
    plane.visibility = 0;
    await BABYLON.ImportMeshAsync("https://raw.githubusercontent.com/CedricGuillemet/dump/master/starryassets/ancient_ruins05k-png.glb", scene);

    var staticMeshes = [];
    var staticMeshesNav = [];
    scene.meshes.forEach((mesh) => {
        mesh.receiveShadows = true;
        staticMeshes.push(mesh);
        if (mesh.name.includes("defground") ||mesh.name.includes("Ground") || mesh.name.includes("Stones") || mesh.name.includes("Stone_Sculpture_Sculpture_0")) {
            staticMeshesNav.push(mesh);
        }
    });
    scene.getMeshByName("Ground_Ground_0").scaling.set(2,1,2);

    const source = "https://raw.githubusercontent.com/CedricGuillemet/dump/master/starryassets/env/";
    const files = [
        `${source}px.png`,
        `${source}py.png`,
        `${source}pz.png`,
        `${source}nx.png`,
        `${source}ny.png`,
        `${source}nz.png`,
        ];  

    var envTexture = BABYLON.CubeTexture.CreateFromImages(files, scene);
    //scene.environmentTexture 

    // Create a skydome
    const skydome = BABYLON.MeshBuilder.CreateBox("sky", { size: 1000, sideOrientation: BABYLON.Mesh.BACKSIDE }, scene);
    skydome.position.y = 0;
    skydome.rotation.y = Math.PI;
    skydome.isPickable = false;
    const sky = new BABYLON.BackgroundMaterial("skyMaterial", scene);
    sky.reflectionTexture = envTexture.clone();
    sky.reflectionTexture.coordinatesMode = BABYLON.Texture.SKYBOX_MODE;
    skydome.material = sky;

    // Shadows
    var light00 = new BABYLON.SpotLight("*spot00", new BABYLON.Vector3(0, 12, 8), new BABYLON.Vector3(0, -1, -1), 1.2, 20, scene);
	light00.shadowMinZ = 1;
    light00.shadowMaxZ = 400; 
    light00.intensity = 4;
    light00.angle = Math.PI * 0.5;
    light00.diffuse.set(1,0.5,0.1);

    if (!engine.hostInformation.isMobile)
    {
        var shadowGenerator = new BABYLON.ShadowGenerator(512, light00);
        shadowGenerator.bias = 0.001;
        shadowGenerator.normalBias = 0.02;
        shadowGenerator.usePoissonSampling = true;
        shadowGenerator.contactHardeningLightSizeUVRatio = 0.05;
        shadowGenerator.setDarkness(0.3);

        staticMeshes.forEach((mesh)=>{
            shadowGenerator.getShadowMap().renderList.push(mesh);
        });
    }

    const maxAgentRadius = 0.15;
    const AGENT_COUNT = 30;

    const cellSize = 0.5
    const navmeshParameters = {cs: cellSize, ch: 0.5, walkableRadius: Math.ceil(maxAgentRadius / cellSize), maxObstacles: 0, };
    const { navMesh, navMeshQuery } = await navigationPlugin.createNavMeshAsync(staticMeshesNav, navmeshParameters);
    /*
    const debugNavMesh = navigationPlugin.createDebugNavMesh(scene)
    const material = new BABYLON.StandardMaterial("debug")
    material.emissiveColor = BABYLON.Color3.Magenta()
    material.disableLighting = true
    debugNavMesh.material = material
    */

    fixMaterials(scene, []);

    const crowd = navigationPlugin.createCrowd(AGENT_COUNT, maxAgentRadius, scene);

    const agentParams = {
        radius: 0.5,
        height: 0.5,
        maxAcceleration: 4.0,
        maxSpeed: 2.0,
        separationWeight: 1.0,
    };

    const clustered = new BABYLON.ClusteredLightContainer("clustered", [], scene);
    var agentDatas = [];

    var getRandomPos = function() {
        var pickedPoint = new BABYLON.Vector3(Math.random() * 20 - 10, 1, Math.random() * 20 - 10);
        var closest = navigationPlugin.getClosestPoint(pickedPoint);
        return closest;
    };

    var randomGoto = function(index) {
        const agents = crowd.getAgents();
        const destination = getRandomPos();
        crowd.agentGoto(agents[index], destination);
        return destination;
    };

    BABYLON.LoadAssetContainerAsync("https://raw.githubusercontent.com/CedricGuillemet/dump/master/starryassets/lowpoly_firefly-lowres-texture.glb", scene).then((container) => {
        container.meshes[0].scaling.scaleInPlace(2);

        for (let i = 0; i < AGENT_COUNT ; i++)
        {
            const plane2Entries = container.instantiateModelsToScene(undefined, false, { doNotInstantiate: true });
            const firefly = plane2Entries.rootNodes[0];
            firefly.position.y = 1.;
            plane2Entries.animationGroups[1].start(true, Math.random() * 0.1 + 0.9);
            const pointLight = new BABYLON.PointLight("point" + i, new BABYLON.Vector3(0,0.1,0), scene);
            pointLight.diffuse = new BABYLON.Color3(1,0.5,0.1);
            pointLight.range = 2;
            pointLight.intensity = 8;//
            clustered.addLight(pointLight);
            pointLight.parent = firefly;

            // crowd
            const agentTransform = new BABYLON.TransformNode("agentTransform", scene);
            const agentIndex = crowd.addAgent(getRandomPos(), agentParams, agentTransform);
            firefly.parent = agentTransform;

            agentDatas[i] = {mesh: agentTransform, idx: agentIndex, target: randomGoto(i), light: pointLight, ttc: 0};
        }

        container.meshes[0].setEnabled(false);

        let time = 0.;
        scene.onBeforeRenderObservable.add(()=> {
            time += engine.getDeltaTime() * 0.001;
            for(let i = 0;i<agentDatas.length;i++) {
                var ag = agentDatas[i];
                ag.ttc -= engine.getDeltaTime();
                ag.mesh.position = crowd.getAgentPosition(ag.idx);
                //ag.light.intensity = 0.9 + Math.sin(time + i) * 0.1;
                
                let vel = crowd.getAgentVelocity(ag.idx);
                crowd.getAgentNextTargetPathToRef(ag.idx, ag.target);
                
                if (vel.length() > 0.01) {
                    vel.normalize();
                    var desiredRotation = Math.atan2(vel.x, vel.z);
                    ag.mesh.rotation.y = ag.mesh.rotation.y + (desiredRotation - ag.mesh.rotation.y) * 0.05;
                }

                if (BABYLON.Vector3.Distance(ag.mesh.position, ag.target) < 0.1 || ag.ttc < 0) {
                    ag.target = randomGoto(i);
                    ag.ttc = Math.random() * 2000 + 10000;
                }
            }
        });
        engine.hideLoadingUI();
    });
    
    return scene;
}