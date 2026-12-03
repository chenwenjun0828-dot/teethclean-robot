"""MuJoCo RGB-D snapshots, selection masks and capture provenance."""
import importlib.metadata
import uuid
import numpy as np
from PIL import Image
from perception.infrastructure.camera_geometry import (
    intrinsics_from_fovy, depth_to_points_mm, scan_to_camera_true_mm, camera_world_transform_m,
)
from perception.infrastructure.io import ensure_empty_directory, file_hash, make_cloud, save_cloud, write_json
from perception.registration.config import jaw_names


def capture_rgbd(model,data,camera_name,width,height):
    import mujoco
    camera_id=model.camera(camera_name).id
    with mujoco.Renderer(model,height=height,width=width) as renderer:
        renderer.update_scene(data,camera=camera_name)
        rgb=renderer.render().copy()
        renderer.enable_depth_rendering()
        depth=renderer.render().copy()
        renderer.enable_segmentation_rendering()
        segmentation=renderer.render().copy()
    return {
        "rgb":rgb,"depth_m":depth,"segmentation":segmentation,
        "intrinsics":intrinsics_from_fovy(width,height,float(model.cam_fovy[camera_id])),
        "camera_name":camera_name,
    }


def valid_depth_mask(depth_m,minimum_mm,maximum_mm):
    if not 0 < minimum_mm < maximum_mm:
        raise ValueError("Invalid depth range")
    return np.isfinite(depth_m) & (depth_m>=minimum_mm/1000) & (depth_m<=maximum_mm/1000)


def selection_mask(frame,model,jaw,config):
    depth=frame["depth_m"]
    mask=valid_depth_mask(depth,config["min_depth_mm"],config["max_depth_mm"])
    if config["mask_mode"] == "ideal_segmentation":
        import mujoco
        ids=[model.geom("dental_"+name+"_visual").id for name in jaw_names(jaw)]
        seg=frame["segmentation"]
        mask &= np.isin(seg[:,:,0],ids) & (seg[:,:,1]==int(mujoco.mjtObj.mjOBJ_GEOM))
    elif config["mask_mode"] == "depth_roi":
        x0,y0,x1,y1=map(int,config["roi"])
        height,width=depth.shape
        if not 0<=x0<x1<=width or not 0<=y0<y1<=height:
            raise ValueError("Invalid or empty image ROI")
        roi=np.zeros(depth.shape,bool);roi[y0:y1,x0:x1]=True
        mask &= roi
    else:
        raise ValueError("Unknown mask mode")
    return mask


def save_capture(out,frame,model,data,jaw,config):
    mask=selection_mask(frame,model,jaw,config)
    points,colors=depth_to_points_mm(frame["depth_m"],frame["rgb"],frame["intrinsics"],mask)
    if not len(points):
        raise ValueError("No valid dental points; check camera pose, ROI and depth range")
    shared=np.allclose(data.body("dental_mandibular").xpos,data.body("dental_maxillary").xpos,atol=1e-8) and np.allclose(data.body("dental_mandibular").xmat,data.body("dental_maxillary").xmat,atol=1e-8)
    if jaw=="both" and not shared:
        raise ValueError("Both jaws must share the scan frame; register them separately")
    out=ensure_empty_directory(out)
    Image.fromarray(frame["rgb"]).save(out/"rgb.png")
    np.save(out/"depth_m.npy",frame["depth_m"])
    np.save(out/"segmentation.npy",frame["segmentation"])
    np.save(out/"valid_mask.npy",mask)
    preview=np.zeros(mask.shape,np.uint8)
    preview[mask]=np.clip(
        255*(frame["depth_m"][mask]*1000-config["min_depth_mm"])/
        (config["max_depth_mm"]-config["min_depth_mm"]),0,255,
    ).astype(np.uint8)
    Image.fromarray(preview).save(out/"depth_preview.png")
    save_cloud(out/"camera_mm.ply",make_cloud(points,colors))
    evaluation=out/"evaluation";evaluation.mkdir()
    for name in jaw_names(jaw):
        np.save(evaluation/f"T_camera_scan_true_{name}.npy",
                scan_to_camera_true_mm(data,name,frame["camera_name"]))
    metadata={
        "capture_id":uuid.uuid4().hex,"jaw":jaw,"units":"mm",
        "frame":"camera_cv","depth_unit":"m","camera":frame["camera_name"],
        "intrinsics":frame["intrinsics"],"resolution":[frame["rgb"].shape[1],frame["rgb"].shape[0]],
        "mask_mode":config["mask_mode"],"roi":config["roi"],
        "min_depth_mm":config["min_depth_mm"],"max_depth_mm":config["max_depth_mm"],
        "valid_points":len(points),"simulation_time":float(data.time),"qpos":data.qpos.tolist(),
        "scan_frames_shared":bool(shared),
        "T_world_camera_cv_m":camera_world_transform_m(data,frame["camera_name"]).tolist(),
        "config":config,
        "source_hashes":{name:file_hash(config[name+"_mesh"]) for name in jaw_names(jaw)},
        "reference_line_hashes":{name:file_hash(config[name+"_line"]) for name in jaw_names(jaw)},
        "versions":{package:importlib.metadata.version(package) for package in ("mujoco","numpy","open3d","opencv-python","Pillow")},
        "file_hashes":{name:file_hash(out/name) for name in ("rgb.png","depth_m.npy","segmentation.npy","valid_mask.npy","camera_mm.ply")},
    }
    write_json(out/"capture_metadata.json",metadata)
    return metadata
