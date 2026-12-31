import * as THREE from 'three';
import { FullScreenQuad } from 'three/examples/jsm/postprocessing/Pass.js';

/**
 * HighlightManager - Handles link highlighting and hover information display
 */
export class HighlightManager {
    constructor(sceneManager) {
        this.sceneManager = sceneManager;
        this.currentHighlightedLink = null;
        this.selectedLink = null;

        this.maskScene = new THREE.Scene();
        this.maskScene.background = new THREE.Color(0x000000);
        this.selected = new THREE.MeshBasicMaterial({ color: 0xffffff });
        this.occluder = new THREE.MeshBasicMaterial({ color: 0x000000 });
        this.mask = new THREE.WebGLRenderTarget(1, 1, { samples: 4 });
        this.size = new THREE.Vector2();
        this.pixel = new THREE.Vector2();
        this.glow = new THREE.WebGLRenderTarget(1, 1, { depthBuffer: false });
        const vertexShader = `
            varying vec2 vUv;
            void main() {
                vUv = uv;
                gl_Position = vec4(position.xy, 0.0, 1.0);
            }
        `;
        // Blur at half resolution. The two axes use the same Gaussian weights.
        this.blur = new FullScreenQuad(new THREE.ShaderMaterial({
            depthTest: false,
            depthWrite: false,
            uniforms: {
                mask: { value: this.mask.texture },
                pixel: { value: this.pixel }
            },
            vertexShader,
            fragmentShader: `
                uniform sampler2D mask;
                uniform vec2 pixel;
                varying vec2 vUv;
                void main() {
                    vec2 stepX = vec2(2.0 * pixel.x, 0.0);
                    float sum = 0.204 * texture2D(mask, vUv).r;
                    const float weights[4] = float[4](0.180, 0.124, 0.066, 0.028);
                    for (int i = 0; i < 4; i++) {
                        vec2 offset = float(i + 1) * stepX;
                        sum += weights[i] * (texture2D(mask, vUv + offset).r
                                           + texture2D(mask, vUv - offset).r);
                    }
                    gl_FragColor = vec4(sum, 0.0, 0.0, 1.0);
                }
            `
        }));
        this.outline = new FullScreenQuad(new THREE.ShaderMaterial({
            transparent: true,
            depthTest: false,
            depthWrite: false,
            uniforms: {
                mask: { value: this.mask.texture },
                glow: { value: this.glow.texture },
                pixel: { value: this.pixel }
            },
            vertexShader,
            fragmentShader: `
                uniform sampler2D mask;
                uniform sampler2D glow;
                uniform vec2 pixel;
                varying vec2 vUv;

                float glowPair(float offset) {
                    vec2 dy = vec2(0.0, offset * pixel.y);
                    return texture2D(glow, vUv + dy).r + texture2D(glow, vUv - dy).r;
                }

                void main() {
                    float center = texture2D(mask, vUv).r;
                    float edge = 0.0;
                    for (int i = 0; i < 8; i++) {
                        float angle = float(i) * 0.785398163;
                        vec2 offset = 1.35 * pixel * vec2(cos(angle), sin(angle));
                        edge = max(edge, texture2D(mask, vUv + offset).r);
                    }
                    // Combine adjacent vertical taps using bilinear filtering.
                    float halo = 0.204 * texture2D(glow, vUv).r
                               + 0.304 * glowPair(2.816) + 0.094 * glowPair(6.596);
                    float rim = smoothstep(0.0, 1.0, edge);
                    float alpha = (1.0 - center) * mix(0.90 * halo, 0.98, rim);
                    vec3 color = mix(vec3(1.0, 0.70, 0.02), vec3(1.0, 0.91, 0.24), rim);
                    gl_FragColor = vec4(color, alpha);
                }
            `
        }));
    }

    selectLink(link, currentModel) {
        if (!link?.threeObject) return;
        this.selectedLink = link;
        this.highlightLink(link, currentModel);
    }

    highlightLink(link, currentModel) {
        if (!link?.threeObject || this.currentHighlightedLink?.threeObject === link.threeObject) return;
        if (this.selectedLink && this.selectedLink.threeObject !== link.threeObject) return;
        this.currentHighlightedLink = link;
        this.showHoverInfo(link, currentModel);
        this.sceneManager.redraw();
    }

    unhighlightLink(link) {
        if (this.selectedLink || !link || this.currentHighlightedLink?.threeObject !== link.threeObject) return;
        this.clearHighlight();
    }

    // Render only rigid visual geometry, sharing the live transforms and geometry.
    // Other links write depth into the mask so hidden contours never show through.
    renderOutline() {
        const root = this.currentHighlightedLink?.threeObject;
        if (!root) return;
        const { renderer, camera, visualizationManager } = this.sceneManager;
        let count = 0;
        let hasSelection = false;
        meshLoop: for (const mesh of visualizationManager.visualMeshes) {
            if (mesh.material.visible === false || !camera.layers.test(mesh.layers)) continue;
            let owner = null;
            for (let node = mesh; node; node = node.parent) {
                if (!node.visible) continue meshLoop;
                if (!owner && (node === root || node.isURDFLink || node.type === 'URDFLink')) {
                    owner = node;
                }
            }
            const selected = owner === root;
            hasSelection ||= selected;
            const material = selected ? this.selected : this.occluder;
            let proxy = this.maskScene.children[count++];
            if (!proxy) {
                proxy = new THREE.Mesh(mesh.geometry, material);
                proxy.matrixAutoUpdate = false;
                this.maskScene.add(proxy);
            }
            proxy.geometry = mesh.geometry;
            proxy.material = material;
            proxy.matrix.copy(mesh.matrixWorld);
        }
        while (this.maskScene.children.length > count) {
            this.maskScene.remove(this.maskScene.children.at(-1));
        }
        if (!hasSelection) return;

        // Use CSS pixels to keep the width constant on high-DPI displays.
        renderer.getSize(this.size);
        if (!this.size.x || !this.size.y) return;
        this.mask.setSize(this.size.x, this.size.y);
        this.glow.setSize(Math.ceil(this.size.x / 2), Math.ceil(this.size.y / 2));
        this.pixel.set(1 / this.size.x, 1 / this.size.y);
        const target = renderer.getRenderTarget();
        const autoClear = renderer.autoClear;
        try {
            renderer.setRenderTarget(this.mask);
            renderer.render(this.maskScene, camera);
            renderer.setRenderTarget(this.glow);
            this.blur.render(renderer);
            renderer.setRenderTarget(target);
            renderer.autoClear = false;
            this.outline.render(renderer);
        } finally {
            renderer.autoClear = autoClear;
            renderer.setRenderTarget(target);
        }
    }

    dispose() {
        this.maskScene.clear();
        this.mask.dispose();
        this.glow.dispose();
        this.blur.material.dispose();
        this.blur.dispose();
        this.selected.dispose();
        this.occluder.dispose();
        this.outline.material.dispose();
        this.outline.dispose();
    }

    /**
     * Show hover information (Link name, parent Joint name, mass, pose)
     */
    showHoverInfo(link, currentModel) {
        const hoverInfo = document.getElementById('hover-info');
        const jointNameEl = document.getElementById('hover-joint-name');
        const linkNameEl = document.getElementById('hover-link-name');
        const linkMassEl = document.getElementById('hover-link-mass');
        const linkPoseEl = document.getElementById('hover-link-pose');

        if (!hoverInfo || !jointNameEl || !linkNameEl || !linkMassEl || !linkPoseEl) return;

        // Line 1: Display Link name
        linkNameEl.textContent = `Link: ${link.name || 'Unknown'}`;

        // Line 2: Display parent Joint name (skip fixed joints, find the actual joint controlling this link)
        let parentJointName = 'None (Base Link)';
        let parentJointType = '';  // Save joint type

        // Use same logic to find movable parent joint
        let currentLink = link.threeObject;
        while (currentLink) {
            const parentObject = currentLink.parent;

            if (parentObject && (parentObject.type === 'URDFJoint' || parentObject.isURDFJoint)) {
                const jointName = parentObject.name;
                if (jointName && currentModel?.joints && currentModel.joints.has(jointName)) {
                    const joint = currentModel.joints.get(jointName);

                    // If it's a movable joint, display it
                    if (joint.type !== 'fixed') {
                        parentJointName = jointName;
                        parentJointType = joint.type;  // Save joint type
                        break;
                    }

                    // If it's a fixed joint, continue searching upward
                    const parentLink = parentObject.parent;
                    if (parentLink && (parentLink.type === 'URDFLink' || parentLink.isURDFLink)) {
                        currentLink = parentLink;
                        continue;
                    }
                }
            }

            break;
        }

        // Display joint name, add type in parentheses if available
        if (parentJointType) {
            jointNameEl.textContent = `Joint: ${parentJointName} (${parentJointType})`;
        } else {
            jointNameEl.textContent = `Joint: ${parentJointName}`;
        }

        // Line 3: Display mass (including all child links connected via fixed joints)
        let totalMass = 0;
        let hasMass = false;
        let mergedLinks = [];  // Collect all merged link names

        // Recursively calculate mass of all fixed child links
        const calculateTotalMass = (linkObj, isRoot = true) => {
            // Get current link's mass and name
            const linkName = linkObj.name;
            if (linkName && currentModel?.links && currentModel.links.has(linkName)) {
                const linkData = currentModel.links.get(linkName);

                // Record link name (root link handled separately)
                if (!isRoot) {
                    mergedLinks.push(linkName);
                }

                // Accumulate mass
                if (linkData.inertial && linkData.inertial.mass !== undefined && linkData.inertial.mass > 0) {
                    totalMass += linkData.inertial.mass;
                    hasMass = true;
                }
            }

            // Traverse child objects, find child links connected via fixed joints
            for (const child of linkObj.children) {
                if (child.isURDFJoint || child.type === 'URDFJoint') {
                    const jointName = child.name;
                    if (jointName && currentModel?.joints && currentModel.joints.has(jointName)) {
                        const joint = currentModel.joints.get(jointName);

                        // If it's a fixed joint, continue accumulating child link's mass
                        if (joint.type === 'fixed') {
                            for (const grandChild of child.children) {
                                if (grandChild.type === 'URDFLink' || grandChild.isURDFLink) {
                                    calculateTotalMass(grandChild, false);
                                }
                            }
                        }
                    }
                }
            }
        };

        // Start calculating total mass from current link
        calculateTotalMass(link.threeObject, true);

        if (hasMass) {
            linkMassEl.textContent = `Mass: ${totalMass.toFixed(4)} kg`;
        } else {
            linkMassEl.textContent = 'Mass: N/A';
        }

        // Line 4: Display merged links (if any)
        const mergedLinksEl = document.getElementById('hover-merged-links');
        if (mergedLinksEl) {
            if (mergedLinks.length > 0) {
                mergedLinksEl.textContent = `Includes: ${mergedLinks.join(', ')}`;
                mergedLinksEl.style.display = 'block';
            } else {
                mergedLinksEl.style.display = 'none';
            }
        }

        // Line 5: Display link position and orientation
        if (linkPoseEl && link.threeObject) {
            const linkPos = new THREE.Vector3();
            const linkQuat = new THREE.Quaternion();
            const linkEuler = new THREE.Euler();

            link.threeObject.getWorldPosition(linkPos);
            link.threeObject.getWorldQuaternion(linkQuat);
            linkEuler.setFromQuaternion(linkQuat, 'XYZ');

            const num_sig_figs = 4; // Decimals to display
            const quatX = linkQuat.x.toFixed(num_sig_figs);
            const quatY = linkQuat.y.toFixed(num_sig_figs);
            const quatZ = linkQuat.z.toFixed(num_sig_figs);
            const quatW = linkQuat.w.toFixed(num_sig_figs);

            const rollRad = linkEuler.x.toFixed(num_sig_figs);
            const pitchRad = linkEuler.y.toFixed(num_sig_figs);
            const yawRad = linkEuler.z.toFixed(num_sig_figs);

            const rollDeg = THREE.MathUtils.radToDeg(linkEuler.x).toFixed(num_sig_figs);
            const pitchDeg = THREE.MathUtils.radToDeg(linkEuler.y).toFixed(num_sig_figs);
            const yawDeg = THREE.MathUtils.radToDeg(linkEuler.z).toFixed(num_sig_figs);

            const positionBlock =
                `Position (world):\n` +
                `- x = ${linkPos.x.toFixed(num_sig_figs)} m` +
                `- y = ${linkPos.y.toFixed(num_sig_figs)} m` +
                `- z = ${linkPos.z.toFixed(num_sig_figs)} m\n`;
            const orientationBlock =
            `Orientation (world):\n` +
            `- Quat: x=${quatX} y=${quatY} z=${quatZ} w=${quatW}\n` +
            `- RPY (deg): r=${rollRad} p=${pitchRad} y=${yawRad}\n` +
            `- RPY (rad): r=${rollDeg} p=${pitchDeg} y=${yawDeg}\n`;

            linkPoseEl.textContent = positionBlock + orientationBlock;
            linkPoseEl.style.display = 'block';
        } else if (linkPoseEl) {
            linkPoseEl.textContent = 'Link pose: N/A';
            linkPoseEl.style.display = 'block';
        }

        // Show tooltip
        hoverInfo.classList.add('visible');
    }

    /**
     * Hide hover information
     */
    hideHoverInfo() {
        const hoverInfo = document.getElementById('hover-info');
        if (hoverInfo) {
            hoverInfo.classList.remove('visible');
        }
    }

    /**
     * Clear all highlights
     */
    clearHighlight() {
        this.selectedLink = null;
        this.currentHighlightedLink = null;
        this.maskScene.clear();
        this.hideHoverInfo();
        this.sceneManager.redraw();
    }
}
