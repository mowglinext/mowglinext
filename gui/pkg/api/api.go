package api

import (
	"log"

	"github.com/gin-contrib/cors"
	"github.com/gin-gonic/gin"
	"github.com/mowglinext/mowglinext/docs"
	"github.com/mowglinext/mowglinext/pkg/providers"
	"github.com/mowglinext/mowglinext/pkg/types"
	swaggerfiles "github.com/swaggo/files"
	ginSwagger "github.com/swaggo/gin-swagger"
)

// gin-swagger middleware
// swagger embed files

func NewAPI(dbProvider types.IDBProvider, dockerProvider types.IDockerProvider, rosProvider types.IRosProvider, firmwareProvider *providers.FirmwareProvider, irriSenseProvider *providers.IrriSenseProvider, remoteAccessProvider *providers.RemoteAccessProvider, notificationProvider *providers.NotificationProvider, fleetProvider *providers.FleetProvider, fleetCoordinator *providers.FleetCoordinator) {
	httpAddr, err := dbProvider.Get("system.api.addr")
	if err != nil {
		log.Fatal(err)
	}

	gin.SetMode(gin.ReleaseMode)
	docs.SwaggerInfo.BasePath = "/api"
	r := gin.Default()
	config := cors.DefaultConfig()
	config.AllowAllOrigins = true
	config.AllowWebSockets = true
	r.Use(cors.New(config))
	r.Use(updateMaintenanceMiddleware)
	webDirectory, err := dbProvider.Get("system.api.webDirectory")
	if err != nil {
		log.Fatal(err)
	}
	webDir := string(webDirectory)
	registerWebUI(r, webDir)
	apiGroup := r.Group("/api")
	apiGroup.Use(apiGzipCompression())
	HealthRoutes(apiGroup, rosProvider)
	ConfigRoute(apiGroup, dbProvider)
	SettingsRoutes(apiGroup, dbProvider)
	GNSSRoutes(apiGroup, dbProvider, dockerProvider)
	ContainersRoutes(apiGroup, dockerProvider)
	MowgliNextRoutes(apiGroup, rosProvider)
	SetupRoutes(apiGroup, firmwareProvider)
	SystemRoutes(apiGroup)
	VersionsRoutes(apiGroup, dockerProvider)
	UpdatesRoutes(apiGroup, dockerProvider)
	UpdaterRoutes(apiGroup, rosProvider, dbProvider, remoteAccessProvider.MaintenanceQuiescent)
	DiagnosticsRoutes(apiGroup, dockerProvider, rosProvider, dbProvider)
	RosbagRoutes(apiGroup, dockerProvider)
	BlackboxRoutes(apiGroup, dbProvider, rosProvider)
	WeatherRoutes(apiGroup, dbProvider)
	ParamsRoutes(apiGroup, rosProvider, dbProvider)
	NtripRoutes(apiGroup)
	CalibrationRoutes(apiGroup, rosProvider, dbProvider)
	DriveTuningRoutes(apiGroup, dbProvider, dockerProvider)
	ScheduleRoutes(apiGroup, dbProvider)
	IrriSenseRoutes(apiGroup, irriSenseProvider)
	RemoteAccessRoutes(apiGroup, remoteAccessProvider)
	NotificationRoutes(apiGroup, notificationProvider)
	ImportRoutes(apiGroup, rosProvider, dbProvider)
	MapBackupRoutes(apiGroup, rosProvider)
	FleetRoutes(apiGroup, fleetProvider, fleetCoordinator)
	tileServer, err := dbProvider.Get("system.map.enabled")
	if err != nil {
		log.Fatal(err)
	}
	if string(tileServer) == "true" {
		TilesProxy(r, dbProvider)
	}
	r.GET("/swagger/*any", ginSwagger.WrapHandler(swaggerfiles.Handler))
	r.Run(string(httpAddr))
}
