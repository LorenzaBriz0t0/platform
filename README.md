# Aircraft platform

The terminal workflow uses Python 3.13. AVL runs inside Docker Compose.

## Start AVL

```sh
docker compose up --build -d --wait
docker compose exec avl sh
```

Use `docker-compose` if your installation provides Compose as a standalone command.
The first start downloads and builds AVL 3.52. The named `avl_cache` volume
holds the archive, executable, and MIT examples across restarts, container
recreation, and image rebuilds. Keep the volume when stopping the service with
`docker compose down`.

The checkout is mounted at `/workspace`, so reports written under it are
available on the host.
