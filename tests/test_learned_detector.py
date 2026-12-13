from apn.perception.learned import UltralyticsDetector


def test_learned_detector_reports_clear_optional_dependency_error(monkeypatch):
    import builtins
    original = builtins.__import__
    def guarded(name, *args, **kwargs):
        if name == "ultralytics":
            raise ImportError("not installed")
        return original(name, *args, **kwargs)
    monkeypatch.setattr(builtins, "__import__", guarded)
    try:
        UltralyticsDetector("weights.pt")
    except RuntimeError as exc:
        assert "pip install" in str(exc)
    else:
        raise AssertionError("Expected optional dependency message")
