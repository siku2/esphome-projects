from bean.voxel_cloud import upload


def test_chunks_split_runs_and_size_in_millimeters() -> None:
    positions = {
        0: (0.001, 0.0, -0.5),
        1: (0.002, 0.0, 0.0),
        2: (0.0, 0.0, 0.0),
        5: (1.0, 2.0, 3.0),
    }
    assert upload.chunks(positions, size=2) == [
        (0, [1, 2], [0, 0], [-500, 0]),
        (2, [0], [0], [0]),
        (5, [1000], [2000], [3000]),
    ]
