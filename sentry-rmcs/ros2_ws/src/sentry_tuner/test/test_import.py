def test_tuner_module_imports():
    import sentry_tuner.tuner as tuner

    assert hasattr(tuner, "main")