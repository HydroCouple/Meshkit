API Reference
=============

Generated from the :mod:`meshkit` package and the type stub of its native
extension, ``meshkit/_meshkit.pyi``.

.. module:: meshkit

.. data:: __version__

   The package version, for example ``"0.2.0"``.

Meshing
-------

.. autofunction:: meshkit.run

.. autofunction:: meshkit.start

.. autoclass:: meshkit._meshkit.Job
   :members:

Results
-------

.. autoclass:: meshkit.MeshResult
   :members:

Source preparation
------------------

.. autofunction:: meshkit.prepare_sources

.. autofunction:: meshkit.prepared_request

Corridor patches
----------------

.. autofunction:: meshkit.make_swept_patch

.. autofunction:: meshkit.make_bank_pair_patch

.. autofunction:: meshkit.join_corridors

Files
-----

.. autofunction:: meshkit.read

.. autofunction:: meshkit.write

Build information
-----------------

.. autofunction:: meshkit.capabilities
