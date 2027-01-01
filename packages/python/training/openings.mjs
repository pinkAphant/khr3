import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { createHash } from "node:crypto";
import * as c from "@khr3/c12";
import { validateKhrGlb } from "@khr3/core/glb";

const [, , kit, output] = process.argv;
if (!kit || !output) throw Error("Pass the existing kit folder and output folder");
const {pieces} = JSON.parse(fs.readFileSync(path.join(kit, "kit_verification_receipts.json")));
const assets = {};
fs.mkdirSync(path.join(output, "kit"), {recursive:true});
for (const {slug,c12Kind,hostKind} of pieces) {
    assert.match(slug, /^[a-z0-9_]+$/);
    const file = slug + ".glb";
    const bytes = fs.readFileSync(path.join(kit,file));
    assert.ok(validateKhrGlb(new Uint8Array(bytes)).valid, file);
    fs.writeFileSync(path.join(output,"kit",file),bytes);
    assets[c12Kind] ??= [];
    assets[c12Kind].push({file,hostKind,sha256:createHash("sha256").update(bytes).digest("hex")});
}
fs.writeFileSync(path.join(output,"kit","manifest.json"),JSON.stringify(assets,null,2));

const rows=[];
for(let yaw=0;yaw<12;yaw++) for(let side=0;side<4;side++) {
    const pad=c.latticePose(0,0,yaw);
    const edge=c.worldSockets("FoundationSquare",pad).filter(s=>s.kind==="edge")[side];
    const pose={pos:edge.mid,yaw:edge.yaw};
    const split=[5,10].includes(yaw)?"valid":"train";
    const group="c12-edge/"+yaw+"/"+side;
    const add=(task,prompt,target)=>rows.push({task,prompt,target:JSON.stringify(target),group,split,photo:null});
    for(const kind of ["DoorLeaf","WindowLeaf","GarageDoor","DoubleDoor"]) {
        const frame=assets[kind][0].hostKind;
        const index=c.createPlacementIndex();
        for(const piece of [{id:"pad",kind:"FoundationSquare",pose:pad},{id:"frame",kind:frame,pose},{id:"insert",kind,pose}])
            assert.ok(c.placePiece(index,piece).ok);
        const modules=index.pieces.map(p=>({instanceId:p.id,kind:p.kind,position:c.poseToFloat(p.pose).position,yawStep:p.pose.yaw}));
        add("c12","Place a 3 m square foundation at the origin, yaw "+yaw*30+" degrees. On zero-based edge "+side+" fit a "+kind+" with its own compatible frame. Keep pad, frame and insert separate.",
            {schema:"kolmo.c12-layout",schemaVersion:1,modules});
        const interior=c.createBuildingInterior(index);
        const old=interior.apertures.get("insert");
        assert.ok(old);
        const wrong=frame==="WallFrame"?"DoorLeaf":"GarageDoor";
        assert.equal(c.replaceAperture(interior,"insert",wrong).ok,false);
        assert.equal(interior.apertures.get("insert"),old);
        const next=kind==="DoubleDoor"?"GarageDoor":kind==="GarageDoor"?"DoubleDoor":kind;
        if(next===kind && assets[kind].length===1)continue;
        const replacement=assets[next][Number(next===kind)].file;
        const result=c.replaceAperture(interior,"insert",next);
        assert.ok(result.ok,result.reason);
        assert.equal(index.pieces.find(p=>p.id==="frame").kind,frame);
        assert.equal(index.pieces.find(p=>p.id==="insert").kind,next);
        assert.deepEqual(result.aperture.c12Pose,pose);
        const request=next===kind?"paired shutters":next;
        add("c12_insert","Replace "+assets[kind][0].file+" with "+request+" on edge "+side+" of the square at yaw "+yaw*30+" degrees. Keep the frame and socket.",
            {frame:assets[frame][0].file,insert:replacement,kind:next,position:modules[2].position,yawStep:pose.yaw});
    }
}
fs.writeFileSync(path.join(output,"openings.jsonl"),rows.map(x=>JSON.stringify(x)).join("\n")+"\n");
console.log({assets:pieces.length,rows:rows.length});
