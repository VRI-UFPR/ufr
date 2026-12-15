
typedef struct {char dados[256];} link_t;
link_t* ufr_subscriber(const char* text, ...);
link_t* ufr_publisher(const char* text, ...);
int ufr_get(link_t* link, const char* format, ...);
int ufr_put(link_t* link, const char* format, ...);

