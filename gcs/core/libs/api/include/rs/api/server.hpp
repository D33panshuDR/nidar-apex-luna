#pragma once
// gRPC API (doc 02 §4): thin adapters from rs.v1 services to GcsApp. Handlers run on gRPC's thread pool and
// hop onto the executor with GcsApp::call (bounded wait); they never block on a vehicle.
// Metadata: "x-rs-actor" (who; default "operator"), "x-rs-correlation-id" (optional; generated if absent).

#include <memory>
#include <string>

#include "rs/app/gcs_app.hpp"

namespace grpc {
class Server;
}

namespace rs::api {

class GrpcServer {
 public:
  explicit GrpcServer(app::GcsApp& app);
  ~GrpcServer();
  // Binds and starts serving; returns the bound port (useful with "127.0.0.1:0" in tests).
  Result<int> start(const std::string& listen);
  void shutdown();

 private:
  struct Services;
  app::GcsApp& app_;
  std::unique_ptr<Services> services_;
  std::unique_ptr<grpc::Server> server_;
};

}  // namespace rs::api
