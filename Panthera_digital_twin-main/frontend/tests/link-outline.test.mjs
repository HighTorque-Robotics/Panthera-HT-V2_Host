import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import { HighlightManager } from '../src/renderer/HighlightManager.js';

test('outline follows the visible link without recoloring it or its children', () => {
    const root = new THREE.Group();
    const child = new THREE.Group();
    child.isURDFLink = true;
    const arm = new THREE.Mesh(new THREE.BoxGeometry(), new THREE.MeshStandardMaterial());
    const finger = new THREE.Mesh(arm.geometry, arm.material);
    root.add(arm, child);
    child.add(finger);
    const original = arm.material;
    let target = null;
    const renderer = {
        autoClear: true,
        getSize: v => v.set(800, 600),
        getRenderTarget: () => target,
        setRenderTarget: value => { target = value; },
        render() {}
    };
    const manager = new HighlightManager({
        renderer, camera: new THREE.PerspectiveCamera(),
        visualizationManager: { visualMeshes: [arm, finger] }, redraw() {}
    });
    manager.showHoverInfo = manager.hideHoverInfo = () => {};
    manager.highlightLink({ threeObject: root });
    manager.renderOutline();
    const [selected, occluder] = manager.maskScene.children;
    assert.equal(selected.material, manager.selected);
    assert.equal(occluder.material, manager.occluder);
    assert.equal(arm.material, original);
    assert.equal(finger.material, original);
    assert.equal(target, null);
    assert.equal(renderer.autoClear, true);

    root.position.x = 1;
    child.visible = false;
    root.updateMatrixWorld();
    manager.renderOutline();
    assert.ok(selected.matrix.equals(arm.matrixWorld));
    assert.equal(manager.maskScene.children.length, 1);
    manager.clearHighlight();
    assert.equal(manager.maskScene.children.length, 0);
    manager.dispose();
});

test('click pins the hovered link until another selection or an explicit clear', () => {
    const manager = new HighlightManager({ redraw() {} });
    manager.showHoverInfo = manager.hideHoverInfo = () => {};
    const arm = { name: 'link2', threeObject: new THREE.Group() };
    const finger = { name: 'gripper_L_link', threeObject: new THREE.Group() };

    manager.highlightLink(arm);
    manager.selectLink({ ...arm });
    manager.unhighlightLink(arm);
    manager.highlightLink(finger);
    assert.equal(manager.currentHighlightedLink.threeObject, arm.threeObject);

    manager.selectLink(finger);
    manager.unhighlightLink(finger);
    assert.equal(manager.currentHighlightedLink, finger);

    manager.clearHighlight();
    assert.equal(manager.selectedLink, null);
    assert.equal(manager.currentHighlightedLink, null);
    manager.highlightLink(arm);
    assert.equal(manager.currentHighlightedLink, arm);
    manager.unhighlightLink(arm);
    assert.equal(manager.currentHighlightedLink, null);
    manager.dispose();
});
