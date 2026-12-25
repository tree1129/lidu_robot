import json, time


def check(io):
    from vision import Detector

    d = Detector()
    for _ in range(4):
        s = io.status()
        scene = io.jpeg()
        t = time.monotonic()
        hits = d.detect(scene.jpeg)
        print(
            json.dumps(
                dict(
                    state=s,
                    image=scene.size,
                    dt=scene.sync,
                    projection=scene.error or "ok",
                    points=0 if scene.cloud is None else len(scene.cloud),
                    located=sum(scene.locate(h) is not None for h in hits),
                    inference=round(time.monotonic() - t, 3),
                    windows=len(hits),
                ),
                ensure_ascii=False,
            )
        )


if __name__ == "__main__":
    from sensors import Inputs, rclpy

    rclpy.init()
    io = Inputs()
    try:
        io.wait_ready()
        check(io)
    finally:
        io.close()
        rclpy.shutdown()
