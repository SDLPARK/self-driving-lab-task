FROM python:3.12-slim-bookworm@sha256:632b142d1919e68b62ff253ce73cec78dc0ea7ae7809f096f50e36311ac3d0b2
RUN apt-get update && apt-get install -y -o Acquire::Retries=5 --no-install-recommends libgl1 libxrender1 libxext6 libsm6 && rm -rf /var/lib/apt/lists/*
RUN pip install --no-cache-dir cadquery-ocp==7.9.3.1.1 numpy==2.4.6 scipy==1.18.1 python-fcl==0.7.0.11
COPY . /tests/
RUN mkdir -p /app/output /logs/verifier
