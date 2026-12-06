# defmt-print decodes the Rust firmware's log (ha_bms.FwLog).
FROM rust:1-slim AS defmt
RUN cargo install defmt-print --version 1.0.0 --locked

FROM python:3.12-slim
RUN pip install --no-cache-dir paho-mqtt==2.1.0 pyserial==3.5
COPY --from=defmt /usr/local/cargo/bin/defmt-print /usr/local/bin/defmt-print
COPY batlog.py ha_bms.py /app/
ENV PYTHONUNBUFFERED=1
CMD ["python", "/app/batlog.py"]
