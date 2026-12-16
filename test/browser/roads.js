import * as T from 'three';
import { fixtures } from './road-cases.mjs';

const host = document.querySelector('main');
const renderer = new T.WebGLRenderer({ antialias:true });
host.append(renderer.domElement);
renderer.setClearColor(0x1b2934);
renderer.setScissorTest(true);
const labels = {
  T:'T-junction', plus:'Grade and bank', oblique:'Oblique crossing',
  inside:'Inside curve', outside:'Outside curve', bridge:'Separate levels',
};
const cases = Object.entries(fixtures()).map(([key, network]) => {
  const {positions, indices} = network;
  const geometry = new T.BufferGeometry();
  geometry.setAttribute('position', new T.BufferAttribute(positions, 3));
  geometry.setIndex(new T.BufferAttribute(indices, 1));
  geometry.computeVertexNormals();
  geometry.computeBoundingBox();
  const target = geometry.boundingBox.getCenter(new T.Vector3());
  const material = new T.MeshStandardMaterial({color:0x96ddce, roughness:1, flatShading:true});
  const scene = new T.Scene();
  const sun = new T.DirectionalLight(0xffedcf, 2.1);
  sun.position.set(1,1,-1);
  scene.add(new T.Mesh(geometry,material), new T.HemisphereLight(0xe5faff,0x576380,1.7), sun);
  const tile = document.createElement('section');
  tile.textContent = labels[key];
  const caption = document.createElement('small');
  caption.textContent = positions.length/3 + ' vertices · ' + indices.length/3 + ' triangles';
  tile.append(caption);
  host.append(tile);
  return {tile, scene, target, geometry};
});

const wire = new T.MeshBasicMaterial({color:0x96ddce,wireframe:true});
const buttons = document.querySelectorAll('button');
function draw(mode) {
  renderer.setSize(host.clientWidth, host.clientHeight);
  for (const button of buttons) button.setAttribute('aria-pressed', button.textContent === mode);
  for (const {tile, scene, target, geometry} of cases) {
    const width = tile.clientWidth, height = tile.clientHeight - 60;
    const y = host.clientHeight - tile.offsetTop - tile.clientHeight;
    renderer.setViewport(tile.offsetLeft, y, width, height);
    renderer.setScissor(tile.offsetLeft, y, width, tile.clientHeight);
    const camera = new T.OrthographicCamera(-width/2, width/2, height/2, -height/2, .1, 500);
    const grazing = mode === 'Grazing';
    camera.up.set(0,grazing ? 1 : 0,grazing ? 0 : -1);
    camera.position.copy(target).add(grazing ? new T.Vector3(80,13,120) : new T.Vector3(0,150,0));
    camera.lookAt(target);
    camera.updateMatrixWorld();
    const projected = new T.Box3().setFromBufferAttribute(
      geometry.attributes.position.clone().applyMatrix4(camera.matrixWorldInverse));
    const span = projected.getSize(new T.Vector3());
    const midpoint = projected.getCenter(new T.Vector3());
    camera.translateX(midpoint.x);
    camera.translateY(midpoint.y);
    camera.zoom = .9*Math.min(width/span.x,height/span.y);
    camera.updateProjectionMatrix();
    scene.overrideMaterial = mode === 'Wireframe' ? wire : null;
    renderer.render(scene, camera);
  }
  host.dataset.mode = mode;
}
for (const button of buttons) button.onclick = () => draw(button.textContent);
window.onresize = () => draw(host.dataset.mode);
draw('Overhead');
