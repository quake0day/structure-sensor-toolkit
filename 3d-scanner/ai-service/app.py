"""3D Reconstruction Service - FastAPI server.

Accepts PLY point clouds, performs mesh reconstruction via:
1. Open3D Poisson Surface Reconstruction (fast, reliable baseline)
2. TripoSR AI model (optional, higher quality single-image-to-3D)
"""

import os
import io
import tempfile
import logging
from pathlib import Path

import numpy as np
import open3d as o3d
import trimesh
from fastapi import FastAPI, UploadFile, File, HTTPException, Query
from fastapi.responses import FileResponse, JSONResponse
from fastapi.middleware.cors import CORSMiddleware

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("mesh-service")

app = FastAPI(title="3D Reconstruction Service")
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])

MODELS_DIR = Path(__file__).parent.parent / "models"
MODELS_DIR.mkdir(exist_ok=True)


def preprocess_point_cloud(pcd: o3d.geometry.PointCloud,
                           voxel_size: float = 2.0,
                           nb_neighbors: int = 20,
                           std_ratio: float = 2.0) -> o3d.geometry.PointCloud:
    """Clean and downsample point cloud."""
    logger.info(f"Input points: {len(pcd.points)}")

    # Remove statistical outliers
    pcd, mask = pcd.remove_statistical_outlier(nb_neighbors=nb_neighbors, std_ratio=std_ratio)
    logger.info(f"After outlier removal: {len(pcd.points)}")

    # Voxel downsample
    if voxel_size > 0:
        pcd = pcd.voxel_down_sample(voxel_size=voxel_size)
        logger.info(f"After voxel downsample ({voxel_size}mm): {len(pcd.points)}")

    # Estimate normals (required for Poisson)
    pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=10.0, max_nn=30))
    pcd.orient_normals_consistent_tangent_plane(k=15)

    return pcd


def poisson_reconstruction(pcd: o3d.geometry.PointCloud,
                           depth: int = 9,
                           density_threshold: float = 0.01) -> trimesh.Trimesh:
    """Poisson surface reconstruction."""
    logger.info(f"Running Poisson reconstruction (depth={depth})...")

    mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
        pcd, depth=depth, linear_fit=True
    )

    # Remove low-density vertices (noisy areas)
    densities = np.asarray(densities)
    threshold = np.quantile(densities, density_threshold)
    vertices_to_remove = densities < threshold
    mesh.remove_vertices_by_mask(vertices_to_remove)

    mesh.compute_vertex_normals()
    logger.info(f"Mesh: {len(mesh.vertices)} vertices, {len(mesh.triangles)} triangles")

    # Convert Open3D mesh to trimesh
    vertices = np.asarray(mesh.vertices)
    faces = np.asarray(mesh.triangles)
    vertex_normals = np.asarray(mesh.vertex_normals)

    tri_mesh = trimesh.Trimesh(vertices=vertices, faces=faces, vertex_normals=vertex_normals)
    return tri_mesh


def ball_pivot_reconstruction(pcd: o3d.geometry.PointCloud) -> trimesh.Trimesh:
    """Ball pivoting surface reconstruction (alternative method)."""
    logger.info("Running Ball Pivoting reconstruction...")

    distances = pcd.compute_nearest_neighbor_distance()
    avg_dist = np.mean(distances)
    radii = [avg_dist * 1.5, avg_dist * 3.0, avg_dist * 6.0]

    mesh = o3d.geometry.TriangleMesh.create_from_point_cloud_ball_pivoting(
        pcd, o3d.utility.DoubleVector(radii)
    )
    mesh.compute_vertex_normals()

    vertices = np.asarray(mesh.vertices)
    faces = np.asarray(mesh.triangles)
    logger.info(f"Mesh: {len(vertices)} vertices, {len(faces)} triangles")

    return trimesh.Trimesh(vertices=vertices, faces=faces)


@app.get("/health")
async def health():
    return {"status": "ok", "methods": ["poisson", "ball_pivot"]}


@app.post("/reconstruct")
async def reconstruct(
    file: UploadFile = File(...),
    method: str = Query("poisson", enum=["poisson", "ball_pivot"]),
    voxel_size: float = Query(2.0, ge=0, le=20, description="Voxel downsample size in mm"),
    depth: int = Query(9, ge=4, le=12, description="Poisson octree depth"),
    output_format: str = Query("glb", enum=["glb", "obj", "ply", "stl"]),
):
    """Reconstruct 3D mesh from point cloud PLY file."""
    try:
        # Read uploaded PLY
        content = await file.read()
        logger.info(f"Received file: {file.filename}, size: {len(content)} bytes")

        # Save to temp file for Open3D
        with tempfile.NamedTemporaryFile(suffix=".ply", delete=False) as tmp:
            tmp.write(content)
            tmp_path = tmp.name

        # Load point cloud
        pcd = o3d.io.read_point_cloud(tmp_path)
        os.unlink(tmp_path)

        if len(pcd.points) < 100:
            raise HTTPException(status_code=400, detail=f"Too few points: {len(pcd.points)}")

        # Preprocess
        pcd = preprocess_point_cloud(pcd, voxel_size=voxel_size)

        # Reconstruct
        if method == "poisson":
            mesh = poisson_reconstruction(pcd, depth=depth)
        else:
            mesh = ball_pivot_reconstruction(pcd)

        # Center the mesh
        mesh.vertices -= mesh.center_mass

        # Export
        output_path = str(MODELS_DIR / f"reconstruction.{output_format}")
        mesh.export(output_path)
        logger.info(f"Exported to {output_path}")

        return FileResponse(
            output_path,
            media_type="application/octet-stream",
            filename=f"model.{output_format}"
        )

    except HTTPException:
        raise
    except Exception as e:
        logger.error(f"Reconstruction failed: {e}", exc_info=True)
        raise HTTPException(status_code=500, detail=str(e))


@app.post("/reconstruct/preview")
async def reconstruct_preview(file: UploadFile = File(...)):
    """Quick preview: return simplified mesh stats without full reconstruction."""
    content = await file.read()
    with tempfile.NamedTemporaryFile(suffix=".ply", delete=False) as tmp:
        tmp.write(content)
        tmp_path = tmp.name

    pcd = o3d.io.read_point_cloud(tmp_path)
    os.unlink(tmp_path)

    bbox = pcd.get_axis_aligned_bounding_box()
    return JSONResponse({
        "points": len(pcd.points),
        "bounds": {
            "min": bbox.min_bound.tolist(),
            "max": bbox.max_bound.tolist(),
        },
        "center": pcd.get_center().tolist(),
    })


if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=8081)
