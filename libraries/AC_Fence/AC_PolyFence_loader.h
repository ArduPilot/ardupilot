#pragma once

#include "AC_Fence_config.h"
#include <AP_Math/AP_Math.h>

// CIRCLE_INCLUSION_INT stores the radius an a 32-bit integer in
// metres.  This was a bug, and CIRCLE_INCLUSION was created to store
// as a 32-bit float instead.  We save as _INT in the case that the
// radius looks like an integer as a backwards-compatibility measure.
// For 4.2 we might consider only loading _INT and always saving as
// float, and in 4.3 considering _INT invalid

// CODE_REMOVAL
// ArduPilot 4.7 no longer stores circle radiuses that look like
//   integers as integer item types, so any time a fence is saved the
//   use of the deprecated types is fixed.
// ArduPilot 4.8 warns if it loads an integer item, warns user to re-upload the fence
// ArduPilot 4.9 warns if it loads an integer item, warns user to re-upload the fence
// ArduPilot 4.10 removes support for them

enum class AC_PolyFenceType : uint8_t {
    END_OF_STORAGE        = 99,
    POLYGON_INCLUSION     = 98,
    POLYGON_EXCLUSION     = 97,
#if AC_POLYFENCE_CIRCLE_INT_SUPPORT_ENABLED
    CIRCLE_EXCLUSION_INT  = 96,
#endif  // AC_POLYFENCE_CIRCLE_INT_SUPPORT_ENABLED
    RETURN_POINT          = 95,
#if AC_POLYFENCE_CIRCLE_INT_SUPPORT_ENABLED
    CIRCLE_INCLUSION_INT  = 94,
#endif // #if AC_POLYFENCE_CIRCLE_INT_SUPPORT_ENABLED
    CIRCLE_EXCLUSION      = 93,
    CIRCLE_INCLUSION      = 92,
    HOME_CIRCLE_INCLUSION = 91,
    // BREACH_ACTION is not a fence area: it holds the breach actions
    // (MAVLink MAV_FENCE_ACTION values, tried in order) of the polygon or
    // circle stored immediately after it
    BREACH_ACTION         = 90,
};

#define AC_POLYFENCE_NUM_BREACH_ACTIONS 3

// a FenceItem is just a means of passing data about an item into
// and out of the polyfence loader.  It uses a AC_PolyFenceType to
// indicate the item type, assuming each fence type is made up of
// only one sort of item.
// TODO: make this a union (or use subclasses) to save memory
class AC_PolyFenceItem {
public:
    AC_PolyFenceType type;
    Vector2l loc;
    uint8_t vertex_count;
    float radius;
    uint8_t actions[AC_POLYFENCE_NUM_BREACH_ACTIONS]; // BREACH_ACTION only
};

#if AP_FENCE_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Common/Location.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

class AC_PolyFence_loader
{

public:

    AC_PolyFence_loader(AP_Int8 &total, const AP_UInt16 &options) :
        _total(total),
        _options(options) {}

    /* Do not allow copies */
    CLASS_NO_COPY(AC_PolyFence_loader);

    void init();

    // methods primarily for MissionItemProtocol_Fence to use:
    // return the total number of points stored
    uint16_t num_stored_items() const { return _eeprom_item_count; }
    // Read from the persistent storage into an item object
    bool get_item(const uint16_t seq, AC_PolyFenceItem &item) WARN_IF_UNUSED;

    ///
    /// exclusion polygons
    ///
    /// returns number of polygon exclusion zones defined
    uint8_t get_exclusion_polygon_count() const {
        return _num_loaded_exclusion_boundaries;
    }

    /// returns pointer to array of exclusion polygon points and num_points is filled in with the number of points in the polygon
    /// points are offsets in cm from EKF origin in NE frame
    Vector2f* get_exclusion_polygon(uint16_t index, uint16_t &num_points) const;

    /// return system time of last update to the exclusion polygon points
    uint32_t get_exclusion_polygon_update_ms() const {
        return _load_time_ms;
    }

    ///
    /// inclusion polygons
    ///
    /// returns number of polygon inclusion zones defined
    uint8_t get_inclusion_polygon_count() const {
        return _num_loaded_inclusion_boundaries;
    }

    /// returns pointer to array of inclusion polygon points and num_points is filled in with the number of points in the polygon
    /// points are offsets in cm from EKF origin in NE frame
    Vector2f* get_inclusion_polygon(uint16_t index, uint16_t &num_points) const;

    /// return system time of last update to the inclusion polygon points
    uint32_t get_inclusion_polygon_update_ms() const {
        return _load_time_ms;
    }

    ///
    /// exclusion circles
    ///
    /// returns number of exclusion circles defined
    uint8_t get_exclusion_circle_count() const {
        return _num_loaded_circle_exclusion_boundaries;
    }

    /// returns the specified exclusion circle
    /// center is offsets in cm from EKF origin in NE frame, radius is in meters
    bool get_exclusion_circle(uint8_t index, Vector2f &center_pos_cm, float &radius) const;

    /// return system time of last update to the exclusion circles
    uint32_t get_exclusion_circle_update_ms() const {
        return _load_time_ms;
    }

    ///
    /// inclusion circles
    ///
    /// returns number of inclusion circles defined
    uint8_t get_inclusion_circle_count() const {
        return _num_loaded_circle_inclusion_boundaries;
    }

    /// returns the specified inclusion circle
    /// center is offsets in cm from EKF origin in NE frame, radius is in meters
    bool get_inclusion_circle(uint8_t index, Vector2f &center_pos_cm, float &radius) const;

    // false if margin < fence radius 
    bool check_inclusion_circle_margin(float margin) const;

    ///
    /// mavlink
    ///
    //  breached() - returns true if the vehicle has breached any fence
    bool breached() const WARN_IF_UNUSED;
    //  returns true if location is outside the boundary also returns the minimum distance to the fence
    bool breached(const Location& loc, float& distance_outside_fence, Vector2f& fence_direction) const WARN_IF_UNUSED;
    //  breached(Location&) - returns true if location is outside the boundary
    bool breached(const Location& loc) const WARN_IF_UNUSED
    {
        float distance_outside_fence;
        Vector2f breach_direction;
        return breached(loc, distance_outside_fence, breach_direction);
    }

#if AP_FENCE_BREACH_ACTIONS_ENABLED
    // update_breached_areas - records which fence areas loc breaches.
    // Returns true if an area has become breached since the last
    // call, and fills in actions with that area's breach actions.  If
    // several areas become breached together, one with actions of its
    // own is reported; which one is undefined.  While hold is true,
    // areas that become breached are also marked pending, until they
    // are left again (see take_pending_area()).
    bool update_breached_areas(const Location& loc, bool hold, uint8_t actions[AC_POLYFENCE_NUM_BREACH_ACTIONS]) WARN_IF_UNUSED;

    // take_pending_area - fills in actions with the breach actions of
    // an area marked pending (and so still breached) which has actions
    // of its own.  Returns false if there is none.  Clears every
    // pending mark.
    bool take_pending_area(uint8_t actions[AC_POLYFENCE_NUM_BREACH_ACTIONS]) WARN_IF_UNUSED;

    // clear_pending_areas - clears every pending mark
    void clear_pending_areas();

    // get_breached_area_actions - fills in actions with the breach
    // actions of an area that update_breached_areas() last found
    // breached, one with actions of its own if there is one.  Returns
    // false if it found none.
    bool get_breached_area_actions(uint8_t actions[AC_POLYFENCE_NUM_BREACH_ACTIONS]) const WARN_IF_UNUSED;
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED

    // get_closest_loc_within_fence - finds the closest point to loc that does not breach
    // any loaded inclusion/exclusion polygon or circle, expanded/contracted by margin_cm.
    // if loc does not breach the fence then loc_closest is simply set to loc.
    // returns false if no such point could be found (e.g. fence not loaded)
    bool get_closest_loc_within_fence(const Location& loc, float margin_cm, Location& loc_closest) const WARN_IF_UNUSED;

    // returns true if a polygonal include fence could be returned
    bool inclusion_boundary_available() const WARN_IF_UNUSED {
        return _num_loaded_inclusion_boundaries != 0;
    }

    // loaded - returns true if the fences have been loaded from
    // storage and are available for use
    bool loaded() const WARN_IF_UNUSED {
        return _load_time_ms != 0;
    };

    // maximum number of fence points we can store in eeprom
    uint16_t max_items() const;

    // write_fence - validate and write count new_items to permanent storage
    bool write_fence(const AC_PolyFenceItem *new_items, uint16_t count)  WARN_IF_UNUSED;

    /*
     * Loaded Fence functionality
     *
     * methods and members to do with fences stored in memory.  The
     * locations are translated into offset-from-origin-in-metres
     */

    // load polygon points stored in eeprom into
    // _loaded_offsets_from_origin and perform validation.  returns
    // true if load successfully completed
    bool load_from_storage() WARN_IF_UNUSED;

    // allow threads to lock against AHRS update
    // const so that read-only callers (e.g. the scripted-avoidance distance queries)
    // can lock before walking the loaded boundary arrays.  Taking a lock is not a
    // logical mutation, hence the mutable member - as AP_Avoidance does with _rsem.
    HAL_Semaphore &get_loaded_fence_semaphore(void) const {
        return _loaded_fence_sem;
    }

    // call @10Hz to check for fence load being valid
    void update();

    // get_return_point - returns latitude/longitude of return point.
    // This works with storage - the returned vector is absolute
    // lat/lon.
    bool get_return_point(Vector2l &ret) WARN_IF_UNUSED;

    // return total number of fences - polygons and circles
    uint16_t total_fence_count() const {
        return (get_exclusion_polygon_count() +
                get_inclusion_polygon_count() +
                get_exclusion_circle_count() +
                get_inclusion_circle_count());
    }

    // methods to support scripted fence checking and avoidance. Always declared
    // (never behind a build guard - this header is included far too broadly for that
    // to be safe, see AC_PolyFence_loader.cpp); the definition is gated instead.
    // inclusion circles and polygons are queried together because FENCE_OPTIONS
    // INCLUSION_UNION applies across both kinds at once; fence_type reports which kind
    // the returned distance belongs to
    float distance_line_to_inclusion(const Vector2f& start_NE_cm, const Vector2f &end_NE_cm,
                                     AC_PolyFenceType &fence_type) const;
    float distance_line_to_circle_exclusion(const Vector2f& start_NE_cm, const Vector2f &end_NE_cm) const;
    float distance_line_to_polygon_exclusion(const Vector2f& start_NE_cm, const Vector2f &end_NE_cm) const;

#if AP_SDCARD_STORAGE_ENABLED
    bool failed_sdcard_storage(void) const {
        return _failed_sdcard_storage;
    }
#endif

private:
    // multi-thread access support
    mutable HAL_Semaphore _loaded_fence_sem;

    /*
     * Fence storage Index related functions
     */
    // FenceIndex - a class used to store information about a fence in
    // fence storage.
    class FenceIndex {
    public:
        AC_PolyFenceType type;
        uint16_t count;
        uint16_t storage_offset;
    };
    // index_fence_count - returns the number of fences of type
    // currently in the index
    uint16_t index_fence_count(const AC_PolyFenceType type);

    // void_index - free resources for the index, forcing a reindex
    // (typically via check_indexed)
    void void_index() {
        delete[] _index;
        _index = nullptr;
        _index_attempted = false;
        _indexed = false;
    }

    // check_indexed - read eeprom and create index if the index does
    // not already exist
    bool check_indexed() WARN_IF_UNUSED;

    // find_first_fence - return first fence in index of specific type
    FenceIndex *find_first_fence(const AC_PolyFenceType type) const;

    // find_index_for_seq - returns true if seq is contained within a
    // fence.  If it is, entry will be the relevant FenceIndex.  i
    // will be the offset within _loaded_offsets_from_origin where the
    // first point in the fence is found
    bool find_index_for_seq(const uint16_t seq, const FenceIndex *&entry, uint16_t &i) const WARN_IF_UNUSED;
    // find_storage_offset_for_seq - uses the index to return an
    // offset into storage for an item
    bool find_storage_offset_for_seq(const uint16_t seq, uint16_t &offset, AC_PolyFenceType &type, uint16_t &vertex_count_offset) const WARN_IF_UNUSED;

    uint16_t sum_of_polygon_point_counts_and_returnpoint();

    /*
     * storage-related methods - dealing with fence_storage
     */

    // new_fence_storage_magic - magic number indicating fence storage
    // has been formatted for use by polygon fence storage code.
    // FIXME: ensure this is out-of-band for old lat/lon point storage
    static const uint8_t new_fence_storage_magic = 235;

    // validate_fence - returns true if new_items look completely valid
    bool validate_fence(const AC_PolyFenceItem *new_items, uint16_t count) const WARN_IF_UNUSED;

    // _eos_offset - stores the offset in storage of the
    // end-of-storage marker.  Used by low-level manipulation code to
    // extend storage
    uint16_t _eos_offset;

    // formatted - returns true if the fence storage space seems to be
    // formatted for new-style fence storage
    bool formatted() const WARN_IF_UNUSED;
    // format - format the storage space for use by
    // the new polyfence code
    bool format() WARN_IF_UNUSED;


    /*
     * Loaded Fence functionality
     *
     * methods and members to do with fences stored in memory.  The
     * locations are translated into offset-from-origin-in-metres
     */

    // remove resources dedicated to the transformed fences - for
    // example, in _loaded_offsets_from_origin
    void unload();

    // pointer into _loaded_offsets_from_origin where the return point
    // can be found:
    Vector2f *_loaded_return_point;

    // pointer into _loaded_points_lla where the return point
    // can be found:
    Vector2l *_loaded_return_point_lla;

#if AP_FENCE_BREACH_ACTIONS_ENABLED
    // a fence area's breach actions, and its state in
    // update_breached_areas()
    struct AreaState {
        uint8_t actions[AC_POLYFENCE_NUM_BREACH_ACTIONS];
        bool breached : 1;  // breached when update_breached_areas() was last called
        bool pending : 1;   // became breached while breaches were held, and not left since
    };
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED

    class InclusionBoundary {
    public:
        Vector2f *points; // pointer into the _loaded_offsets_from_origin array
        Vector2l *points_lla; // pointer into the _loaded_points_lla array
        uint8_t count; // count of points in the boundary
#if AP_FENCE_BREACH_ACTIONS_ENABLED
        AreaState state;
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED
    };
    InclusionBoundary *_loaded_inclusion_boundary;

    uint8_t _num_loaded_inclusion_boundaries;

    class ExclusionBoundary {
    public:
        Vector2f *points; // pointer into the _loaded_offsets_from_origin array
        Vector2l *points_lla; // pointer into the _loaded_points_lla_lla array
        uint8_t count; // count of points in the boundary
#if AP_FENCE_BREACH_ACTIONS_ENABLED
        AreaState state;
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED
    };
    ExclusionBoundary *_loaded_exclusion_boundary;

    uint8_t _num_loaded_exclusion_boundaries;

    // _loaded_offsets_from_origin - stores x/y offset-from-origin
    // coordinate pairs.  Various items store their locations in this
    // allocation - the polygon boundaries and the return point, for
    // example.
    Vector2f *_loaded_offsets_from_origin;
    Vector2l *_loaded_points_lla;
    Location loaded_origin; // origin at the time the boundary was loaded

    class ExclusionCircle {
    public:
        Vector2f pos_cm; // vector offset from home in cm
        Vector2l point;  // lat/lng of zone
        float radius;
#if AP_FENCE_BREACH_ACTIONS_ENABLED
        AreaState state;
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED
    };
    ExclusionCircle *_loaded_circle_exclusion_boundary;
    
    uint8_t _num_loaded_circle_exclusion_boundaries;

    class InclusionCircle {
    public:
        Vector2f pos_cm;    // vector offset from home in cm
        Vector2l point;     // scaled lat/lng of zone; INT32_MAX signifies home-centered
        float radius;
#if AP_FENCE_BREACH_ACTIONS_ENABLED
        AreaState state;
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED
        bool is_home_centered() const WARN_IF_UNUSED {
            return point.x == INT32_MAX && point.y == INT32_MAX;
        }
        void set_home_centered() {
            point.x = INT32_MAX;
            point.y = INT32_MAX;
        }
    };
    InclusionCircle *_loaded_circle_inclusion_boundary;

    uint8_t _num_loaded_circle_inclusion_boundaries;

#if AP_FENCE_BREACH_ACTIONS_ENABLED
    // with INCLUSION_UNION, the state of all the inclusion areas
    // together; its actions are those of the area whose leaving
    // breached it
    AreaState _inclusion_union;
    // true if any area may be marked pending
    bool _any_pending;
#endif  // AP_FENCE_BREACH_ACTIONS_ENABLED

    // _load_attempted - true if we have attempted to load the fences
    // from storage into _loaded_circle_exclusion_boundary,
    // _loaded_offsets_from_origin etc etc
    bool _load_attempted;

    // _load_time_ms - from millis(), system time when fence load last
    // succeeded.  Will be zero if fences are not loaded
    uint32_t _load_time_ms;

    // scale_latlon_from_origin - given a latitude/longitude
    // transforms the point to an offset-from-origin and deposits
    // the result into pos_cm.
    bool scale_latlon_from_origin(const Location &origin,
                                  const Vector2l &point,
                                  Vector2f &pos_cm) const WARN_IF_UNUSED;

    // best point found so far by get_closest_loc_within_fence
    struct ClosestCandidate {
        bool found;
        float dist_cm_sq;       // squared distance from the point being moved
        Vector2f pos_cm;        // offset in cm from the fence origin
    };

    // helper for get_closest_loc_within_fence: finds the closest point to pos_cm that is inside the fence and,
    // where possible, at least margin_cm from the edge of every loaded polygon and circle
    //   pos_cm, closest_pos_cm: offsets in cm from the fence origin
    // returns false if no candidate is inside the fence
    bool find_closest_pos_within_fence(const Vector2f &pos_cm, float margin_cm, Vector2f &closest_pos_cm) const;

    // helper for get_closest_loc_within_fence: tests candidate_pos_cm and keeps it as the best point that
    // clears every boundary by margin_cm, and as the best point that is merely inside the fence, if it is
    // closer to pos_cm than the best of each found so far
    //   candidate_pos_cm, pos_cm: offsets in cm from the fence origin
    void consider_candidate(const Vector2f &candidate_pos_cm, const Vector2f &pos_cm, float margin_cm,
                            ClosestCandidate &best_clear, ClosestCandidate &best_inside) const;

    // helper for get_closest_loc_within_fence: returns true if pos_cm (an offset in cm from the fence
    // origin) is at least margin_cm from the edge of every loaded polygon and circle
    bool clears_margin(const Vector2f &pos_cm, float margin_cm) const;

    // helper for get_closest_loc_within_fence: returns the number of loaded inclusion and exclusion polygons
    uint16_t offset_polygon_count() const;

    // helper for get_closest_loc_within_fence: gets polygon idx (inclusion polygons first, then exclusion
    // polygons) and the distance each of its edges must move to its left to move margin_cm into the fence
    //   points, count: polygon vertices (unclosed), as offsets in cm from the fence origin
    // returns false if the polygon has fewer than 3 vertices
    bool get_offset_polygon(uint16_t idx, float margin_cm, const Vector2f *&points, uint16_t &count, float &inset_cm) const;

    // helper for get_closest_loc_within_fence: returns the number of loaded inclusion and exclusion circles
    uint16_t offset_circle_count() const;

    // helper for get_closest_loc_within_fence: gets circle idx (inclusion circles first, then exclusion
    // circles) with its radius changed so that its edge is margin_cm into the fence
    //   center_pos_cm: offset in cm from the fence origin
    // returns false if the circle could not be retrieved or an inclusion circle is smaller than margin_cm
    bool get_offset_circle(uint16_t idx, float margin_cm, Vector2f &center_pos_cm, float &radius_cm) const;

    // helper for get_closest_loc_within_fence: returns vertex i of the polygon moved to where its two
    // neighbouring edges meet once each is moved inset_cm to its left.  At a near hairpin corner the
    // move is limited, so that corner is less than inset_cm from its edges
    //   points, count: polygon vertices (unclosed), as offsets in cm from the fence origin
    //   i: index of the vertex to move
    //   inset_cm: distance to move each edge to its left (the inside of a polygon with positive area)
    Vector2f inset_vertex(const Vector2f *points, uint16_t count, uint16_t i, float inset_cm) const;

    // read_polygon_from_storage - reads vertex_count
    // latitude/longitude points from offset in permanent storage,
    // transforms them into an offset-from-origin and deposits the
    // results into next_storage_point.
    bool read_polygon_from_storage(const Location &origin,
                                   uint16_t &read_offset,
                                   const uint8_t vertex_count,
                                   Vector2f *&next_storage_point,
                                   Vector2l *&next_storage_point_lla) WARN_IF_UNUSED;

    // primitives to write parts of fencepoints out:
    bool write_type_to_storage(uint16_t &offset, AC_PolyFenceType type) WARN_IF_UNUSED;
    bool write_latlon_to_storage(uint16_t &offset, const Vector2l &latlon) WARN_IF_UNUSED;
    bool read_latlon_from_storage(uint16_t &read_offset, Vector2l &latlon) const WARN_IF_UNUSED;

    // methods to write specific types of fencepoint out:
    bool write_eos_to_storage(uint16_t &offset);

    // _total - reference to FENCE_TOTAL parameter.  This is used
    // solely for compatibility with the FENCE_POINT protocol
    AP_Int8 &_total;
    const AP_UInt16 &_options;
    uint8_t _old_total;


    // scan_eeprom - a method that traverses the fence storage area,
    // calling the supplied callback for each fence found.  If the
    // scan fails (for example, the storage is corrupt), then this
    // method will return false.
    FUNCTOR_TYPEDEF(scan_fn_t, void, const AC_PolyFenceType, uint16_t);
    bool scan_eeprom(scan_fn_t scan_fn) WARN_IF_UNUSED;
    // scan_eeprom_count_fences - a static function designed to be
    // massed to scan_eeprom which counts the number of fences and
    // fence items present.  The results of this counting appear in _eeprom_fence_count and _eeprom_item_count
    void scan_eeprom_count_fences(const AC_PolyFenceType type, uint16_t read_offset);
    uint16_t _eeprom_fence_count;
    uint16_t _eeprom_item_count;

    // scan_eeprom_index_fences - a static function designed to be
    // passed to scan_eeprom.  _index must be a pointer to
    // memory sufficient to hold information about all fences present
    // in storage - so it is expected that scan_eeprom_count_fences
    // has been used to count those fences and the allocation already
    // made.  After this method has been called _index will
    // be filled with information about the fences in the fence
    // storage - type, item counts and storage offset.
    void scan_eeprom_index_fences(const AC_PolyFenceType type, uint16_t read_offset);
    // array specifying type of each fence in storage (and a count of
    // items in that fence)
    FenceIndex *_index;
    bool _indexed; // true if indexing successful
    bool _index_attempted; // true if we attempted to index the eeprom
    // _num_fences - count of the number of fences in _index.  This
    // should be equal to _eeprom_fence_count
    uint16_t _num_fences;

    // count_eeprom_fences - refresh the count of fences in permanent storage
    bool count_eeprom_fences() WARN_IF_UNUSED;
    // index_eeprom - (re)allocate and fill in _index
    bool index_eeprom() WARN_IF_UNUSED;

    uint16_t fence_storage_space_required(const AC_PolyFenceItem *new_items, uint16_t count);

#if AP_SDCARD_STORAGE_ENABLED
    // true if we failed to load SDCard storage on init
    bool _failed_sdcard_storage;
#endif
};

#endif // AP_FENCE_ENABLED
