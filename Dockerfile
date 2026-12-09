# ==============================================================================
# Stage 1: Build React + Three.js (R3F) Frontend
# ==============================================================================
FROM node:22-slim AS frontend-builder

WORKDIR /build/frontend-react

COPY frontend-react/package.json frontend-react/package-lock.json ./
RUN npm ci --ignore-scripts

COPY frontend-react/ ./
RUN ./node_modules/.bin/tsc --noEmit && npm run build

# ==============================================================================
# Stage 2: Python 3.12 Runtime (FastAPI + build123d / OCCT + Gmsh + FEA)
# Compatible with Docker local and HuggingFace Spaces (port 7860, UID 1000)
# ==============================================================================
FROM python:3.12-slim AS runtime

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PYTHONPATH=/app:/app/backend \
    MUJOCO_GL=osmesa \
    PORT=7860

WORKDIR /app

# Runtime OpenGL / OSMesa / X11 libraries required by OpenCASCADE (build123d), Gmsh & MuJoCo 4.0
RUN apt-get update && apt-get install -y --no-install-recommends \
    libgl1 \
    libglu1-mesa \
    libosmesa6 \
    libglib2.0-0 \
    libxrender1 \
    libxft2 \
    libxcursor1 \
    libxinerama1 \
    && rm -rf /var/lib/apt/lists/*

COPY backend/requirements.txt ./backend/requirements.txt
RUN pip install --no-cache-dir --only-binary :all: \
    fastapi==0.165.0 \
    "uvicorn[standard]==0.54.0" \
    pydantic==2.14.4 \
    python-multipart==0.0.34 \
    build123d==0.13.0 \
    gmsh==4.15.2 \
    numpy==2.5.5 \
    scipy==1.18.1 \
    scikit-image==0.26.0 \
    trimesh==5.2.2 \
    mujoco==4.0.1 \
    neuralfoil==0.3.3 \
    aerosandbox==4.2.10 \
    meshio==5.3.5 \
    scikit-fem==12.0.2 \
    pillow==13.0.0 \
    ruckig==0.19.4 \
    casadi==3.8.2 \
    httpx==0.28.1

COPY backend/ ./backend/
COPY --from=frontend-builder /build/frontend-react/dist ./frontend-react/dist

# Run as non-root user (UID 1000 compatible with Docker local and HuggingFace Spaces)
RUN useradd -m -u 1000 -s /bin/bash roboforge && \
    mkdir -p /app/exports && \
    chown -R roboforge:roboforge /app && \
    chmod -R 755 /app/exports

USER roboforge

EXPOSE 7860

CMD ["uvicorn", "backend.app.main:app", "--host", "0.0.0.0", "--port", "7860"]
